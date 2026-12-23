const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { WarmPreviewWorkerClient } = require('../worker.ts');
const { resolveGitBaselineSource } = require('../project.ts');
const { findWaypointForSourceLine } = require('../media/preview.ts');

const repoRoot = path.resolve(__dirname, '../../..');
const rightTrenchPath = path.join(repoRoot, 'comp-bot/src/main/java/frc/robot/autos/RightTrenchAuto.java');

void test('warm-JVM stdio worker executes single-segment, whole-auto, diff baseline, compile error stale recovery, and clean shutdown', async () => {
	const sourceText = fs.readFileSync(rightTrenchPath, 'utf8');
	const lines = sourceText.split(/\r?\n/);
	const lineFor = (snippet, start = 0) => {
		const index = lines.findIndex((line, i) => i >= start && line.includes(snippet));
		assert.ok(index >= 0, `Missing source line for ${snippet}`);
		return index + 1;
	};
	const client = new WarmPreviewWorkerClient(repoRoot);

	try {
		await client.ensureStarted();
		const coldStart = performance.now();
		assert.equal(client.isRunning(), true);

		// First authored point of cycle one round-trips to the same waypoint.
		const r1 = await client.requestPreview({
			sourceFile: rightTrenchPath,
			sourceContent: sourceText,
			scope: 'CURSOR',
			cursorLine: lineFor('.point(fromRed(10.089'),
			alliance: 'Blue',
			robotConfigId: '581',
		});
		const coldMs = performance.now() - coldStart;
		assert.equal(r1.ok, true);
		assert.ok(r1.result);
		assert.equal(r1.result.scope, 'SEGMENT');
		assert.equal(r1.result.activeSegmentId, 'cycle-1');
		assert.ok(coldMs < 3000, `Expected cold preview < 3000ms, got ${coldMs.toFixed(1)}ms`);
		assert.ok(r1.result.robotFootprint.frontIntakeExtentMeters > r1.result.robotFootprint.halfLengthMeters);
		const firstLine = lineFor('.point(fromRed(10.089');
		const first = findWaypointForSourceLine(r1.result.waypoints, firstLine);
		assert.equal(first, r1.result.waypoints[0]);
		assert.equal(first.sourceLine, firstLine);

		// Cycle two begins with the trench helper and ends with the shared finish.
		const warmStart = performance.now();
		const r2 = await client.requestPreview({
			sourceFile: rightTrenchPath,
			sourceContent: sourceText,
			scope: 'CURSOR',
			cursorLine: lineFor('.point(fromRed(10.228'),
			alliance: 'Blue',
			robotConfigId: '581',
		});
		const warmMs = performance.now() - warmStart;
		assert.equal(r2.ok, true);
		assert.ok(r2.result);
		assert.equal(r2.result.scope, 'SEGMENT');
		assert.equal(r2.result.activeSegmentId, 'cycle-2');
		assert.ok(warmMs < 1000, `Expected warm preview < 1000ms, got ${warmMs.toFixed(1)}ms`);
		const cycleTwo = r2.result.waypoints;
		assert.equal(cycleTwo.length, 12);
		assert.equal(cycleTwo[0].sourceLine, lineFor('.point(fromRed(13.2'));
		assert.equal(cycleTwo[3].sourceLine, lineFor('.point(fromRed(10.228'));
		assert.equal(cycleTwo.at(-1).sourceLine, lineFor('.point(SHOOT_POSE', cycleTwo[0].sourceLine));
		assert.equal(
			findWaypointForSourceLine(cycleTwo, lineFor('.point(BUMP_LANDING', cycleTwo[0].sourceLine)),
			cycleTwo.at(-2),
		);
		assert.equal(findWaypointForSourceLine(cycleTwo, lineFor('Trailblazer.segment("cycle-2"')), null);

		// 3. Whole Auto toggle on Red alliance -> runs all 3 segments without errors
		const rWhole = await client.requestPreview({
			sourceFile: rightTrenchPath,
			sourceContent: sourceText,
			scope: 'WHOLE_AUTO',
			alliance: 'Red',
			robotConfigId: '581',
		});
		assert.equal(rWhole.ok, true);
		assert.ok(rWhole.result);
		assert.equal(rWhole.result.scope, 'WHOLE_AUTO');
		assert.equal(rWhole.result.alliance, 'Red');
		verifyWebview(r1.result, r2.result, rWhole.result);
		assert.ok(rWhole.result.diagnostics.every((d) => d.severity !== 'ERROR'));

		// A helper call in an untaken branch must not shift the executed goal provenance.
		const helper = [
			'  private static AutoSegment.Builder branchSegment(String name) {',
			'    if (name.isEmpty()) {',
			'      return Trailblazer.segment(name).point(0.0, 0.0);',
			'    }',
			'    return Trailblazer.segment(name);',
			'  }',
			'',
		].join('\n');
		const withBranch = sourceText
			.replace('  static final AutoSegment CYCLE_2_SEGMENT =', helper + '  static final AutoSegment CYCLE_2_SEGMENT =')
			.replace('Trailblazer.segment("cycle-2")', 'branchSegment("cycle-2")');
		const branchPreview = await client.requestPreview({
			sourceFile: rightTrenchPath,
			sourceContent: withBranch,
			scope: 'SEGMENT',
			segmentId: r2.result.activeSegmentId,
			alliance: 'Blue',
			robotConfigId: '581',
		});
		assert.equal(branchPreview.ok, true);
		assert.equal(branchPreview.result.waypoints[0].sourceLine, lineFor('.point(fromRed(13.2') + 6);
		assert.equal(branchPreview.result.waypoints[3].sourceLine, lineFor('.point(fromRed(10.228') + 6);

		const baseline = await client.requestPreview({
			sourceFile: rightTrenchPath,
			// An unsaved edit compares with HEAD, which always compiles against the code it was committed with.
			sourceContent: resolveGitBaselineSource(repoRoot, rightTrenchPath, sourceText + '// edited'),
			scope: 'WHOLE_AUTO',
			alliance: 'Red',
			robotConfigId: '581',
		});
		assert.equal(baseline.ok, true, baseline.errorMessage);
		assert.equal(baseline.result.alliance, 'Red');
		assert.ok(baseline.result.trajectory.length > 0);

		// 4. Compile error returns stale: true and COMPILE_ERROR diagnostic
		const broken = sourceText.replace('.build();', '.build()');
		const rBroken = await client.requestPreview({
			sourceFile: rightTrenchPath,
			sourceContent: broken,
			scope: 'CURSOR',
			cursorLine: lineFor('.point(fromRed(10.089'),
			alliance: 'Blue',
			robotConfigId: '581',
		});
		assert.equal(rBroken.ok, false);
		assert.equal(rBroken.stale, true);
		assert.equal(rBroken.errorCode, 'COMPILE_ERROR');
		assert.ok(Array.isArray(rBroken.diagnostics) && rBroken.diagnostics.length > 0);
	} finally {
		client.dispose();
		assert.equal(client.isRunning(), false);
	}
});

function verifyWebview(firstCycle, secondCycle, wholeAuto) {
	const { runInNewContext } = require('node:vm');
	const { createScreenTransform, WAYPOINT_PALETTE } = require('../media/renderer.ts');
	const { boundsToViewport, computeAutoCropBounds } = require('../schema.ts');
	const width = 1000;
	const height = 560;
	const messages = [];
	const elements = new Map();
	const listeners = new Map();
	const timers = new Map();
	let now = 0;
	let timerId = 0;
	let nextFrame;
	let paints = [];
	let arc;

	const context = new Proxy(
		{
			beginPath() {
				arc = null;
			},
			arc(x, y, radius) {
				arc = { x, y, radius };
			},
			stroke() {
				if (arc) paints.push({ ...arc, color: this.strokeStyle });
			},
			fill() {
				if (arc) paints.push({ ...arc, color: this.fillStyle });
			},
		},
		{ get: (target, key) => target[key] ?? (() => {}) },
	);

	function element(name) {
		if (!elements.has(name)) {
			elements.set(name, {
				dataset: {},
				style: {},
				scrollWidth: 0,
				clientWidth: width,
				clientHeight: height,
				setAttribute() {},
				replaceChildren() {},
				append() {},
				getBoundingClientRect: () => ({ left: 0, top: 0, width, height }),
				getContext: () => context,
				addEventListener: (type, callback) => listeners.set(`${name}:${type}`, callback),
			});
		}
		return elements.get(name);
	}

	runInNewContext(fs.readFileSync(path.join(__dirname, '../media/preview.bundle.js'), 'utf8'), {
		document: {
			body: { dataset: {} },
			querySelector: element,
			querySelectorAll: () => [],
			createElement: () => ({ ...element('button'), dataset: {}, querySelector: element }),
		},
		window: {
			addEventListener: (type, callback) => listeners.set(type, callback),
			requestAnimationFrame: (callback) => {
				nextFrame = callback;
				return 1;
			},
		},
		Image: class {},
		acquireVsCodeApi: () => ({
			getState: () => undefined,
			postMessage: (message) => messages.push(message),
		}),
		performance: { now: () => now },
		setTimeout: (callback, delay) => {
			timers.set(++timerId, { callback, at: now + delay });
			return timerId;
		},
		clearTimeout: (id) => timers.delete(id),
	});

	function send(data) {
		listeners.get('message')({ data });
	}

	function frame(at) {
		for (const [id, timer] of timers) {
			if (timer.at <= at) {
				now = timer.at;
				timers.delete(id);
				timer.callback();
			}
		}
		now = at;
		paints = [];
		const render = nextFrame;
		nextFrame = undefined;
		assert.ok(render, 'The canvas scheduled a frame');
		render(at);
	}

	function fitPosition(result, waypoint) {
		const viewport = boundsToViewport(computeAutoCropBounds(result, 1));
		const transform = createScreenTransform(width, height, 1, viewport);
		return { x: transform.toScreenX(waypoint.x), y: transform.toScreenY(waypoint.y) };
	}

	function assertHighlightedAt({ x, y }) {
		assert.ok(
			paints.some(
				(paint) =>
					paint.color === WAYPOINT_PALETTE.stroke && paint.radius === 5 && Math.hypot(paint.x - x, paint.y - y) < 0.01,
			),
			`Expected a highlighted waypoint at (${x}, ${y})`,
		);
	}

	function click({ x, y }) {
		listeners.get('#field-canvas:click')({ clientX: x, clientY: y });
	}

	const first = firstCycle.waypoints[0];
	const fitFirst = fitPosition(firstCycle, first);
	send({ type: 'previewResult', result: firstCycle, sourceRevision: 0, cursorLine: first.sourceLine });
	frame(700);
	assertHighlightedAt(fitFirst);
	assert.ok(paints.some((paint) => paint.color === WAYPOINT_PALETTE.highlightHalo));
	assert.ok(paints.some((paint) => paint.color === WAYPOINT_PALETTE.wedgeStroke));

	click(fitFirst);
	assert.equal(messages.at(-1).type, 'revealLine');
	assert.equal(messages.at(-1).line, first.sourceLine);
	frame(1000);
	assertHighlightedAt({ x: width / 2, y: height / 2 });
	frame(2699);
	assertHighlightedAt({ x: width / 2, y: height / 2 });
	frame(3000);
	assertHighlightedAt(fitFirst);

	const inline = secondCycle.waypoints[3];
	const fitInline = fitPosition(secondCycle, inline);
	send({ type: 'previewResult', result: secondCycle, sourceRevision: 0, cursorLine: inline.sourceLine });
	frame(3700);
	assertHighlightedAt(fitInline);
	send({
		type: 'cursorLineChanged',
		cursorLine: 1,
		segmentId: inline.segmentId,
		sourceRevision: 0,
	});
	frame(3710);
	assert.equal(
		paints.some((paint) => paint.color === WAYPOINT_PALETTE.highlightHalo),
		false,
	);

	send({ type: 'sourceEdited', sourceRevision: 1, editedWaypointLine: inline.sourceLine });
	frame(4000);
	assertHighlightedAt({ x: width / 2, y: height / 2 });
	send({ type: 'sourceEdited', sourceRevision: 2, editedWaypointLine: inline.sourceLine });
	send({ type: 'previewStale', sourceRevision: 2 });
	frame(5999);
	assertHighlightedAt({ x: width / 2, y: height / 2 });
	frame(6300);
	assertHighlightedAt(fitInline);
	send({ type: 'previewResult', result: secondCycle, sourceRevision: 2, cursorLine: inline.sourceLine });
	frame(6600);
	assertHighlightedAt(fitInline);

	const wholeFirst = wholeAuto.waypoints[0];
	const fitWhole = fitPosition(wholeAuto, wholeFirst);
	send({
		type: 'previewResult',
		result: wholeAuto,
		sourceRevision: 2,
		cursorLine: wholeFirst.sourceLine,
		pinnedWholeAuto: true,
	});
	frame(7300);
	assertHighlightedAt(fitWhole);
	click(fitWhole);
	frame(7600);
	assertHighlightedAt({ x: width / 2, y: height / 2 });
	frame(9600);
	assertHighlightedAt(fitWhole);
}

void test('warm-JVM worker reports a planned clip and answers autofix with checked, applicable edits', async () => {
	const rotationPath = path.join(repoRoot, 'comp-bot/src/main/java/frc/robot/autos/TrailblazerTrenchRotationAuto.java');
	const { applyAutofixEdit } = require('../schema.ts');
	// Strafe 4 m from the right trench exit while turning 180°, with no fix: the turn sweeps the climb tower
	const source = fs
		.readFileSync(rotationPath, 'utf8')
		.replace(/START\.getY\(\) \+ [\d.]+/, 'START.getY() + 4.0')
		.replace(/\.reachHeadingBefore\([^)]*\)/, '');
	const params = {
		sourceFile: rotationPath,
		sourceContent: source,
		scope: 'WHOLE_AUTO',
		alliance: 'Blue',
		robotConfigId: '581',
	};
	const client = new WarmPreviewWorkerClient(repoRoot);
	try {
		const preview = await client.requestPreview(params);
		assert.equal(preview.ok, true, preview.errorMessage ?? '');
		const clip = preview.result.clips.find((c) => c.kind === 'PLANNED');
		assert.ok(clip, 'Expected a planned clip');
		assert.equal(clip.label, 'Turn clips blue climb tower');
		assert.equal(clip.cause, 'TURN');
		assert.equal(clip.line, source.split('\n').findIndex((l) => l.includes('.point(END)')) + 1);
		assert.ok(preview.result.diagnostics.some((d) => d.code === 'PATH_CLIP' && d.line === clip.line));

		// A preview request while the fix runs does not cancel it
		const fixing = client.requestAutofix(params, clip);
		const alongside = await client.requestPreview({ ...params, alliance: 'Red' });
		assert.equal(alongside.ok, true);
		const fixes = await fixing;
		assert.equal(fixes.ok, true, fixes.errorMessage ?? '');
		assert.ok(fixes.candidates.length > 0 && fixes.candidates.length <= 3);
		for (const candidate of fixes.candidates) {
			assert.equal(candidate.applicable, true);
			const edited = applyAutofixEdit(source, candidate.edit);
			assert.ok(edited.includes(candidate.code));
			const check = await client.requestPreview({ ...params, sourceContent: edited });
			assert.equal(check.ok, true);
			assert.equal(
				check.result.clips.some((c) => c.kind === 'PLANNED'),
				false,
				candidate.title,
			);
		}
	} finally {
		client.dispose();
	}
});
