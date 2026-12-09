const test = require('node:test');
const assert = require('node:assert/strict');

const { DOGLOG_ROBOT_NAMES, compareRobotModel, parseJsonc, readRobotModel } = require('../robot-config.ts');
const { SCHEMA_VERSION, applyRobotModel } = require('../schema.ts');
const {
	SWERVE_COLORS,
	drawSwerveWidget,
	pickSwerveWidgetSlot,
	swerveSpeedScale,
	swerveWidgetAvoidPoints,
} = require('../media/swerve-widget.ts');

const INCH = 0.0254;

/** A doglog.jsonc in DogLog Studio's shape, with comments and trailing commas. */
function doglogText(robot) {
	return `{
	// DogLog Studio robot config
	"$schema": "https://doglog.studio/doglog.schema.json",
	"robots": [
		{ "name": "581 Beta Bot", "parts": { "Part 0": { "model": "a.glb", }, }, },
		${JSON.stringify(robot)},
	],
}`;
}

const COMP_BOT = {
	name: '581 Comp Bot',
	dimensions: { length: 0.8312, width: 0.8817 },
	parts: {
		Intake: { axis: 'x', min: 0, max: 11.8, unit: 'inches', origin: { x: 0.3, y: 0, z: 0.1 } },
		Hood: { axis: 'pitch', min: 0, max: 40, unit: 'degrees' },
		Climber: { axis: 'z', min: 0, max: 0.5, unit: 'meters' },
	},
};

const JAVA_581 = {
	wheelBaseMeters: 0.5588,
	trackWidthMeters: 0.5969,
	halfLengthMeters: 0.8312 / 2,
	halfWidthMeters: 0.8817 / 2,
	bumperLengthMeters: 0.8312,
	bumperWidthMeters: 0.8817,
	intakeExtensionMeters: 11.8 * INCH,
	frontIntakeExtentMeters: 0.8312 / 2 + 11.8 * INCH,
};

void test('schema version is 3', () => {
	assert.equal(SCHEMA_VERSION, 3);
});

void test('parseJsonc keeps comment markers and commas inside strings', () => {
	assert.deepEqual(parseJsonc('{ "a": "x // y, /* z */", /* c */ "b": [1, 2,], }'), {
		a: 'x // y, /* z */',
		b: [1, 2],
	});
	assert.deepEqual(parseJsonc('{ "q": "say \\"hi\\", ok", }'), { q: 'say "hi", ok' });
});

void test('the comp bot is read from DogLog with its sliding intake and no mismatch', () => {
	const { model, notes } = readRobotModel(doglogText(COMP_BOT), '581');
	assert.deepEqual(notes, []);
	assert.equal(model.name, '581 Comp Bot');
	assert.equal(model.lengthMeters, 0.8312);
	assert.equal(model.widthMeters, 0.8817);
	// Rotating and vertical parts are not drawn
	assert.deepEqual(model.extensions, [{ name: 'Intake', side: 'front', depthMeters: 11.8 * INCH }]);
	assert.deepEqual(compareRobotModel(model, JAVA_581), []);
});

void test('a number for dimensions is a square robot, and parts slide out of the side their origin is on', () => {
	const { model } = readRobotModel(
		doglogText({
			name: '581 Offseason Bot',
			dimensions: 0.75,
			parts: {
				Back: { axis: 'x', min: 0, max: 0.2, unit: 'meters', origin: { x: -0.2 } },
				Right: { axis: 'y', min: -0.1, max: 0, unit: 'meters', origin: { y: -0.3 } },
				Left: { axis: 'y', min: 0, max: 4, unit: 'inches', origin: { y: 0.3 } },
			},
		}),
		'9991',
	);
	assert.equal(model.lengthMeters, 0.75);
	assert.equal(model.widthMeters, 0.75);
	assert.deepEqual(
		model.extensions.map((e) => [e.name, e.side, Number(e.depthMeters.toFixed(4))]),
		[
			['Back', 'back', 0.2],
			['Right', 'right', 0.1],
			['Left', 'left', 0.1016],
		],
	);
});

void test('anything that keeps DogLog from drawing the robot is an info note and falls back to Java', () => {
	const cases = [
		[null, '581', /No doglog\.jsonc/],
		['{ "robots": [', '581', /does not parse/],
		[doglogText({ name: 'Other Bot', dimensions: 1 }), '581', /no robot "581 Comp Bot"/],
		[doglogText({ name: '581 Offseason Bot' }), '9991', /no "dimensions"/],
		[doglogText(COMP_BOT), '9981', /Robot 9981 has no DogLog robot/],
	];
	for (const [text, robot, message] of cases) {
		const { model, notes } = readRobotModel(text, robot);
		assert.equal(model, null);
		assert.equal(notes.length, 1);
		assert.equal(notes[0].severity, 'INFO');
		assert.equal(notes[0].code, 'DOGLOG_ROBOT_CONFIG');
		assert.match(notes[0].message, message);
	}
	assert.equal(DOGLOG_ROBOT_NAMES['9981'], null);
});

void test('a sliding part without a length unit is skipped with a note', () => {
	const robot = { ...COMP_BOT, parts: { Intake: { axis: 'x', min: 0, max: 11.8, origin: { x: 0.3 } } } };
	const { model, notes } = readRobotModel(doglogText(robot), '581');
	assert.deepEqual(model.extensions, []);
	assert.equal(notes.length, 1);
	assert.equal(notes[0].code, 'DOGLOG_PART_UNIT');
	assert.match(notes[0].message, /"Intake"/);
});

void test('DogLog and Java more than 1 mm apart is one warning naming each quantity', () => {
	const robot = {
		...COMP_BOT,
		dimensions: { length: 0.8312 + 0.002, width: 0.8817 + 0.0009 },
		parts: { Intake: { axis: 'x', min: 0, max: 12, unit: 'inches', origin: { x: 0.3 } } },
	};
	const { model } = readRobotModel(doglogText(robot), '581');
	const warnings = compareRobotModel(model, JAVA_581);
	assert.equal(warnings.length, 1);
	assert.equal(warnings[0].severity, 'WARNING');
	assert.equal(warnings[0].code, 'ROBOT_DIMENSIONS_MISMATCH');
	assert.match(warnings[0].message, /bumper length: DogLog 0\.8332 m, Java 0\.8312 m/);
	assert.match(warnings[0].message, /Intake extension: DogLog 0\.3048 m, Java 0\.2997 m/);
	assert.doesNotMatch(warnings[0].message, /bumper width/);
	assert.deepEqual(compareRobotModel(null, JAVA_581), []);
});

void test('the DogLog model changes only the drawn footprint, and leaves the result untouched', () => {
	const result = {
		trajectory: [],
		robotFootprint: { ...JAVA_581, bumperLengthMeters: 0.7, modulePositionsMeters: [] },
	};
	const before = JSON.stringify(result);
	const { model } = readRobotModel(doglogText(COMP_BOT), '581');
	const drawn = applyRobotModel(result, model);
	assert.equal(JSON.stringify(result), before);
	assert.notEqual(drawn, result);
	assert.equal(drawn.robotFootprint.bumperLengthMeters, 0.8312);
	assert.equal(drawn.robotFootprint.halfWidthMeters, 0.8817 / 2);
	assert.equal(drawn.robotFootprint.frontIntakeExtentMeters, 0.8312 / 2 + 11.8 * INCH);
	assert.equal(drawn.robotFootprint.extensions.length, 1);
	assert.deepEqual(drawn.robotFootprint.modulePositionsMeters, []);
	assert.equal(applyRobotModel(result, null), result);
});

/** A canvas context that records the arrows and wheels the widget draws. */
function recordingContext() {
	const calls = [];
	const state = { fillStyle: '', strokeStyle: '' };
	const ctx = {
		lineWidth: 1,
		lineCap: 'butt',
		lineJoin: 'miter',
		font: '',
		textAlign: 'left',
		textBaseline: 'alphabetic',
		get fillStyle() {
			return state.fillStyle;
		},
		set fillStyle(v) {
			state.fillStyle = v;
		},
		get strokeStyle() {
			return state.strokeStyle;
		},
		set strokeStyle(v) {
			state.strokeStyle = v;
		},
	};
	for (const name of [
		'save',
		'restore',
		'beginPath',
		'closePath',
		'moveTo',
		'lineTo',
		'arc',
		'arcTo',
		'rect',
		'clip',
		'fill',
		'stroke',
		'translate',
		'rotate',
		'fillText',
	]) {
		ctx[name] = (...args) => calls.push({ name, args, fill: state.fillStyle, stroke: state.strokeStyle });
	}
	return { ctx, calls };
}

/** The screen directions (radians, y down) of arrows drawn in `color`: each arrow is a translate then a rotate. */
function arrowDirections(calls, color) {
	const out = [];
	for (let i = 1; i < calls.length; i++) {
		if (calls[i].name === 'rotate' && calls[i - 1].name === 'translate') {
			const strokeAfter = calls.slice(i + 1).find((c) => c.name === 'stroke');
			if (strokeAfter && strokeAfter.stroke === color) out.push(calls[i].args[0]);
		}
	}
	return out;
}

function sample(overrides) {
	return {
		headingRadians: 0,
		vxMetersPerSec: 0,
		vyMetersPerSec: 0,
		omegaRadiansPerSec: 0,
		commandedModules: [0, 1, 0, 1, 0, 1, 0, 1],
		achievedModules: [0, 1, 0, 1, 0, 1, 0, 1],
		...overrides,
	};
}

const near = (a, b) => Math.abs(Math.atan2(Math.sin(a - b), Math.cos(a - b))) < 1e-9;

void test('the widget turns module arrows with the robot and the view', () => {
	// Heading 90 deg: the robot's front points up the screen, so a wheel at 0 deg points up (-pi/2 with y down)
	const { ctx, calls } = recordingContext();
	drawSwerveWidget(ctx, 0, 0, 120, {
		sample: sample({ headingRadians: Math.PI / 2, achievedModules: [] }),
		footprint: JAVA_581,
		maxSpeed: 1,
	});
	const commanded = arrowDirections(calls, SWERVE_COLORS.commanded);
	assert.equal(commanded.length, 4);
	assert.ok(
		commanded.every((d) => near(d, -Math.PI / 2)),
		String(commanded),
	);

	// A view turned 90 deg clockwise turns the drawing with it
	const turned = recordingContext();
	drawSwerveWidget(turned.ctx, 0, 0, 120, {
		sample: sample({ headingRadians: Math.PI / 2, achievedModules: [] }),
		footprint: JAVA_581,
		maxSpeed: 1,
		viewRotationRadians: Math.PI / 2,
	});
	assert.ok(arrowDirections(turned.calls, SWERVE_COLORS.commanded).every((d) => near(d, 0)));

	// A negative speed points the arrow the other way along the wheel
	const reversed = recordingContext();
	drawSwerveWidget(reversed.ctx, 0, 0, 120, {
		sample: sample({ commandedModules: [0, -1, 0, -1, 0, -1, 0, -1], achievedModules: [] }),
		footprint: JAVA_581,
		maxSpeed: 1,
	});
	assert.ok(arrowDirections(reversed.calls, SWERVE_COLORS.commanded).every((d) => near(d, Math.PI)));
});

void test('the widget draws achieved under commanded, the chassis velocity robot-relative, and no arrow at rest', () => {
	const { ctx, calls } = recordingContext();
	drawSwerveWidget(ctx, 0, 0, 120, {
		// Field velocity straight up the field while facing it: the arrow points along the robot's front
		sample: sample({
			headingRadians: Math.PI / 2,
			vyMetersPerSec: 2,
			commandedModules: [0, 1, 0, 0, 0, 1, 0, 1],
		}),
		footprint: JAVA_581,
		maxSpeed: 2,
	});
	const strokes = calls.filter((c) => c.name === 'stroke').map((c) => c.stroke);
	assert.ok(strokes.lastIndexOf(SWERVE_COLORS.achieved) < strokes.indexOf(SWERVE_COLORS.commanded));
	assert.equal(arrowDirections(calls, SWERVE_COLORS.commanded).length, 3);
	const velocity = arrowDirections(calls, SWERVE_COLORS.velocity);
	assert.equal(velocity.length, 1);
	assert.ok(near(velocity[0], -Math.PI / 2));
	assert.equal(calls.filter((c) => c.name === 'arc').length, 0);
	assert.deepEqual(
		calls.filter((c) => c.name === 'fillText').map((c) => c.args[0]),
		['FL', 'FR', 'BL', 'BR'],
	);
});

void test('the spin arc runs counterclockwise on screen for a positive spin', () => {
	for (const [omega, anticlockwise] of [
		[0.5, true],
		[-0.5, false],
	]) {
		const { ctx, calls } = recordingContext();
		drawSwerveWidget(ctx, 0, 0, 120, {
			sample: sample({ omegaRadiansPerSec: omega }),
			footprint: JAVA_581,
			maxSpeed: 1,
		});
		const arc = calls.find((c) => c.name === 'arc');
		assert.equal(arc.args[5], anticlockwise);
		// It starts at the robot's front: heading 0 is the canvas's right
		assert.ok(near(arc.args[3], 0));
	}
});

void test('the arrow scale is the fastest module or chassis speed in the run', () => {
	assert.equal(swerveSpeedScale(null), 0);
	const result = {
		trajectory: [
			sample({ vxMetersPerSec: 3, vyMetersPerSec: 4 }),
			sample({ commandedModules: [0, -6.5, 0, 1, 0, 1, 0, 1] }),
		],
	};
	assert.equal(swerveSpeedScale(result), 6.5);
});

void test('the widget goes to the corner the path and robot cross least, preferring earlier corners on ties', () => {
	const slots = [
		{ corner: 'bottom-right', x: 870, y: 410 },
		{ corner: 'top-right', x: 870, y: 48 },
		{ corner: 'top-left', x: 10, y: 48 },
		{ corner: 'bottom-left', x: 10, y: 300 },
	];
	assert.equal(pickSwerveWidgetSlot(slots, [], 120).corner, 'bottom-right');
	const lowerRight = [
		{ x: 900, y: 450 },
		{ x: 950, y: 500 },
	];
	assert.equal(pickSwerveWidgetSlot(slots, lowerRight, 120).corner, 'top-right');
	assert.equal(pickSwerveWidgetSlot([], lowerRight, 120), null);

	// Avoid points cover the path and each sample's bumper corners
	const result = {
		robotFootprint: JAVA_581,
		trajectory: [sample({ x: 1, y: 2 }), sample({ x: 3, y: 2 })],
	};
	const points = swerveWidgetAvoidPoints(result, (x, y) => ({ x: x * 100, y: -y * 100 }));
	assert.equal(points.length, 10);
	assert.deepEqual(points[0], { x: 100, y: -200 });
	assert.ok(points.some((p) => Math.abs(p.x - (100 + JAVA_581.halfLengthMeters * 100)) < 1e-9));
});
