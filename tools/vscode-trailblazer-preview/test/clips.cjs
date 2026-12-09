const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { runInNewContext } = require('node:vm');
const { applyAutofixEdit, computeClipViewport } = require('../schema.ts');
const { clipProblems, inverseEdit, mergeClips } = require('../project.ts');
const { createScreenTransform, hitTestClip } = require('../media/renderer.ts');
const { describeClip, findClipForDiagnostic, findMatchingClip, formatDeltaSeconds } = require('../media/preview.ts');

function pose(x, y, headingDegrees = 0) {
	return { x, y, headingRadians: (headingDegrees * Math.PI) / 180, headingDegrees };
}

function clip(overrides = {}) {
	return {
		id: 'clip-0',
		kind: 'PLANNED',
		segmentId: 'seg-1',
		obstacleId: 'blue-climb-tower',
		obstacleLabel: 'blue climb tower',
		cause: 'TURN',
		label: 'Turn clips blue climb tower',
		firstContact: pose(1.63, 2.87, 285),
		deepest: pose(1.63, 3.34, 315),
		depthMeters: 0.09,
		startProgressMeters: 2.2,
		endProgressMeters: 3.3,
		goalIndex: 0,
		line: 27,
		timeSeconds: 1.06,
		withDisturbances: false,
		...overrides,
	};
}

const FOOTPRINT = { bumperLengthMeters: 0.889, bumperWidthMeters: 0.889 };

void test('clicking a clip frames both bumper outlines with padding', () => {
	const vp = computeClipViewport(clip(), FOOTPRINT, 0.75);
	const half = Math.hypot(0.889, 0.889) / 2;
	assert.ok(Math.abs(vp.centerX - 1.63) < 1e-9);
	assert.ok(Math.abs(vp.centerY - (2.87 + 3.34) / 2) < 1e-9);
	assert.ok(Math.abs(vp.spanX - (2 * half + 1.5)) < 1e-9);
	assert.ok(Math.abs(vp.spanY - (3.34 - 2.87 + 2 * half + 1.5)) < 1e-9);
	// Much tighter than the whole field, so the overlap fills the view
	assert.ok(vp.spanX < 4 && vp.spanY < 4);
});

void test('an autofix edit and its inverse give back the file exactly', () => {
	const source = [
		'class A {',
		'  static final AutoSegment S =',
		'      Trailblazer.segment("s")',
		'          .stopAt(END)',
		'          .build();',
		'}',
		'',
	].join('\n');
	const inline = { line: 4, column: 22, endLine: 4, endColumn: 22, text: '.reachHeadingBefore(1.0)' };
	const ownLine = { line: 4, column: 0, endLine: 4, endColumn: 0, text: '          .through(1.63, 2.59).face(0.0)\n' };
	const swap = { line: 3, column: 18, endLine: 3, endColumn: 21, text: '"t"' };
	for (const edit of [inline, ownLine, swap]) {
		const edited = applyAutofixEdit(source, edit);
		assert.ok(edited.includes(edit.text));
		assert.equal(applyAutofixEdit(edited, inverseEdit(source, edit)), source);
	}
	assert.match(applyAutofixEdit(source, inline), /\.stopAt\(END\)\.reachHeadingBefore\(1\.0\)/);
});

void test('Problems panel lists planned clips on their line, keeping clips from other segments', () => {
	const segments = [
		{ id: 'seg-1', fieldName: 'S1', index: 0, declarationStartLine: 20, declarationEndLine: 22, relatedSpans: [] },
		{ id: 'seg-2', fieldName: 'S2', index: 1, declarationStartLine: 30, declarationEndLine: 32, relatedSpans: [] },
	];
	const whole = {
		scope: 'WHOLE_AUTO',
		activeSegmentId: 'WHOLE_AUTO',
		segments,
		clips: [
			clip(),
			clip({ id: 'clip-1', kind: 'SIMULATED', label: 'Robot hits blue hub', cause: null }),
			clip({ id: 'clip-2', segmentId: 'seg-2', line: null, label: 'Path clips field wall', cause: 'PATH' }),
		],
	};
	let merged = mergeClips(new Map(), whole);
	let problems = clipProblems(merged, segments, 'Blue', '581');
	assert.deepEqual(
		problems.map((p) => [p.line, p.clipId]),
		[
			[27, 'clip-0'],
			[30, 'clip-2'],
		],
	);
	assert.equal(problems[0].message, 'Turn clips blue climb tower at (1.63, 2.87), 9 cm deep (Blue, 581 preview)');

	// Fixing seg-1 in a segment preview clears its entry and keeps seg-2's
	merged = mergeClips(merged, { scope: 'SEGMENT', activeSegmentId: 'seg-1', segments, clips: [] });
	problems = clipProblems(merged, segments, 'Blue', '581');
	assert.deepEqual(
		problems.map((p) => p.clipId),
		['clip-2'],
	);
});

void test('clip dots hit-test, match their diagnostics, and survive a refresh', () => {
	const planned = clip();
	const simulated = clip({
		id: 'clip-1',
		kind: 'SIMULATED',
		cause: null,
		label: 'Robot hits blue climb tower',
		timeSeconds: 2.5,
	});
	const result = { clips: [planned, simulated] };
	const tf = createScreenTransform(800, 400, 1, { centerX: 1.63, centerY: 3, spanX: 4, spanY: 2 });
	const sx = tf.toScreenX(1.63);
	const sy = tf.toScreenY(2.87);
	assert.equal(hitTestClip(result, tf, sx + 3, sy)?.id, 'clip-0');
	assert.equal(hitTestClip(result, tf, sx + 40, sy), null);

	const diag = (code, t) => ({
		severity: 'ERROR',
		code,
		message: '',
		segmentId: 'seg-1',
		targetGoal: 'goal-0',
		timestampSeconds: t,
		line: 27,
	});
	assert.equal(findClipForDiagnostic(result, diag('PATH_CLIP', 1.06))?.id, 'clip-0');
	assert.equal(findClipForDiagnostic(result, diag('KEEPOUT_VIOLATION', 2.4))?.id, 'clip-1');
	assert.equal(findClipForDiagnostic(result, diag('HEADING_TOLERANCE_MISS', 1.06)), null);
	// With the simulated hit folded into the planned clip, its alert opens the planned one
	assert.equal(findClipForDiagnostic({ clips: [planned] }, diag('KEEPOUT_VIOLATION', 1.1))?.id, 'clip-0');

	const moved = clip({ id: 'clip-4', firstContact: pose(1.63, 2.95) });
	assert.equal(findMatchingClip({ clips: [moved] }, planned)?.id, 'clip-4');
	assert.equal(findMatchingClip({ clips: [simulated] }, planned), null);

	assert.equal(formatDeltaSeconds(0.06), '+0.06 s');
	assert.equal(formatDeltaSeconds(-0.12), '−0.12 s');
	assert.equal(formatDeltaSeconds(0.001), '±0.00 s');
	assert.equal(describeClip(planned), '9 cm deep · 1.06 s · line 27');
});

void test('webview: a clip dot shows its label, a click zooms to it, and Fix… asks for checked fixes', () => {
	const elements = new Map();
	const listeners = new Map();
	const posted = [];

	function makeElement(name) {
		const attrs = new Map();
		const children = [];
		const el = {
			name,
			dataset: {},
			style: {},
			hidden: false,
			disabled: false,
			textContent: '',
			className: '',
			title: '',
			value: '',
			clientWidth: 800,
			clientHeight: 400,
			children,
			setAttribute(k, v) {
				attrs.set(k, String(v));
			},
			getAttribute(k) {
				return attrs.get(k) ?? null;
			},
			removeAttribute(k) {
				attrs.delete(k);
			},
			toggleAttribute(k, force) {
				if (force) attrs.set(k, '');
				else attrs.delete(k);
			},
			replaceChildren(...nodes) {
				children.length = 0;
				children.push(...nodes);
			},
			append(...nodes) {
				children.push(...nodes);
			},
			contains(other) {
				return other === el || children.includes(other);
			},
			focus() {},
			select() {},
			setPointerCapture() {},
			hasPointerCapture() {
				return false;
			},
			getBoundingClientRect: () => ({ left: 0, top: 0, width: 800, height: 400 }),
			getContext: () => new Proxy({}, { get: () => () => {} }),
			addEventListener(type, cb) {
				listeners.set(`${name}:${type}`, cb);
			},
		};
		return el;
	}
	function querySelector(sel) {
		if (!elements.has(sel)) elements.set(sel, makeElement(sel));
		return elements.get(sel);
	}
	const all = (node) => [node, ...node.children.flatMap(all)];
	const findText = (root, text) => all(root).find((n) => n.textContent === text);
	const plain = (v) => JSON.parse(JSON.stringify(v));

	querySelector('#clip-card').hidden = true;
	querySelector('#clip-tooltip').hidden = true;
	for (const sel of ['#speed-popover', '#options-popover', '#timeline-hover-line', '#timeline-tooltip']) {
		querySelector(sel).hidden = true;
	}
	let nextFrame;
	runInNewContext(fs.readFileSync(path.join(__dirname, '../media/preview.bundle.js'), 'utf8'), {
		document: {
			body: { dataset: {} },
			addEventListener() {},
			querySelector,
			querySelectorAll: () => [],
			createElement: (tag) => makeElement(tag),
		},
		window: {
			devicePixelRatio: 1,
			addEventListener(type, cb) {
				if (!listeners.has(`win:${type}`)) listeners.set(`win:${type}`, []);
				listeners.get(`win:${type}`).push(cb);
			},
			requestAnimationFrame(cb) {
				nextFrame = cb;
				return 1;
			},
		},
		Image: class {},
		acquireVsCodeApi: () => ({ getState: () => undefined, setState() {}, postMessage: (m) => posted.push(m) }),
		performance: { now: () => 1000 },
		setTimeout: () => 1,
		clearTimeout() {},
	});

	const sample = (t, x, y) => ({
		timestampSeconds: t,
		segmentId: 'seg-1',
		segmentIndex: 0,
		x,
		y,
		headingRadians: 0,
		headingDegrees: 0,
		vxMetersPerSec: 0,
		vyMetersPerSec: 1,
		omegaRadiansPerSec: 0,
		commandedSpeedMetersPerSec: 1,
		achievedSpeedMetersPerSec: 1,
		maxSpeedMetersPerSec: 4,
		slowdownRatio: 0.25,
		paceSecondsPerMeter: 1,
		heatmapNormalized: 0.25,
		progressMeters: y - 0.64,
		limitingFactor: 'NONE',
		status: 'OK',
		diagnostic: '',
	});
	const planned = clip();
	const result = {
		schemaVersion: 3,
		autoClass: 'TestAuto',
		scope: 'WHOLE_AUTO',
		activeSegmentId: 'WHOLE_AUTO',
		segments: [],
		robotConfigId: '581',
		alliance: 'Blue',
		seed: 581,
		totalDurationSeconds: 3,
		phaseTimings: { compileMs: 1, planMs: 1, simMs: 1, totalMs: 3 },
		buildIdentity: { sourceHash: 'a', classpathHash: 'b', compiledAtEpochMs: 0 },
		robotFootprint: {
			wheelBaseMeters: 0.5,
			trackWidthMeters: 0.5,
			halfLengthMeters: 0.4445,
			halfWidthMeters: 0.4445,
			bumperLengthMeters: 0.889,
			bumperWidthMeters: 0.889,
			intakeExtensionMeters: 0.2,
			frontIntakeExtentMeters: 0.64,
		},
		startPose: pose(1.63, 0.64),
		waypoints: [],
		mathPath: { totalLengthMeters: 4, pieces: [], anchors: [], sampledPoses: [] },
		keepouts: { marginMeters: 0, hardPolygons: [], marginPolygons: [] },
		trajectory: [sample(0, 1.63, 0.64), sample(3, 1.63, 4.64)],
		passedMarkers: [],
		headingArrivals: [],
		dominantLimitingFactor: 'NONE',
		minSlowdownRatio: 0.25,
		diagnostics: [
			{
				severity: 'ERROR',
				code: 'PATH_CLIP',
				message: 'Turn clips blue climb tower',
				segmentId: 'seg-1',
				targetGoal: 'goal-0',
				timestampSeconds: 1.06,
				line: 27,
			},
		],
		clips: [planned],
	};
	for (const cb of listeners.get('win:message')) {
		cb({ data: { type: 'previewResult', result, sourceRevision: 1 } });
	}
	nextFrame?.(1000);

	// The PATH_CLIP diagnostic is a timeline alert; clicking it focuses the clip
	const alert = querySelector('#timeline-alerts').children[0];
	assert.ok(alert);
	posted.length = 0;
	alert.onclick();
	const card = querySelector('#clip-card');
	assert.equal(card.hidden, false);
	assert.ok(findText(card, 'Turn clips blue climb tower'));
	assert.ok(findText(card, '9 cm deep · 1.06 s · line 27'));
	assert.deepEqual(plain(posted), [{ type: 'revealLine', line: 27, sourceRevision: 1 }]);
	assert.equal(querySelector('#btn-cursor-time').textContent, '0:01.06');

	// Fix… asks the extension, keyed to what was previewed
	posted.length = 0;
	findText(card, 'Fix…').onclick();
	assert.equal(posted[0].type, 'requestAutofix');
	assert.equal(posted[0].clip.id, 'clip-0');
	assert.equal(posted[0].key, 'Blue|581|1');
	assert.ok(findText(card, 'Checking fixes in simulation…'));

	const candidate = {
		id: 'fix-0',
		kind: 'FINISH_TURN_EARLIER',
		title: 'Finish the turn 1.0 m sooner',
		code: '.reachHeadingBefore(1.0)',
		edit: { line: 27, column: 48, endLine: 27, endColumn: 48, text: '.reachHeadingBefore(1.0)' },
		applicable: true,
		reason: null,
		deltaSeconds: 0.06,
		note: 'In simulation the robot is 4.37° off the heading there, more than its tolerance.',
		path: [
			{ x: 1.63, y: 0.64 },
			{ x: 1.63, y: 4.64 },
		],
		robot: { x: 1.63, y: 2.9, headingRadians: 2.5, headingDegrees: 143.2 },
	};
	for (const cb of listeners.get('win:message')) {
		cb({ data: { type: 'autofixResult', key: 'Blue|581|1', clipId: 'clip-0', ok: true, candidates: [candidate] } });
	}
	assert.ok(findText(card, 'Finish the turn 1.0 m sooner'));
	assert.ok(findText(card, '+0.06 s'));
	assert.ok(findText(card, '.reachHeadingBefore(1.0)'));
	assert.ok(findText(card, candidate.note));

	// Nothing is written until Apply is clicked; Apply sends that one candidate
	assert.equal(
		posted.some((m) => m.type === 'applyAutofix'),
		false,
	);
	findText(card, 'Apply').onclick();
	assert.deepEqual(plain(posted.at(-1)), { type: 'applyAutofix', candidate, sourceRevision: 1 });

	// Once applied, the panel offers Undo
	for (const cb of listeners.get('win:message')) {
		cb({ data: { type: 'autofixState', title: candidate.title } });
	}
	assert.ok(findText(card, 'Applied: Finish the turn 1.0 m sooner'));
	findText(card, 'Undo autofix').onclick();
	assert.deepEqual(plain(posted.at(-1)), { type: 'undoAutofix' });

	// Escape closes the card but keeps the undo row until the edit is undone or edited over
	for (const cb of listeners.get('win:keydown')) cb({ key: 'Escape', preventDefault() {}, stopPropagation() {} });
	assert.equal(findText(card, 'Turn clips blue climb tower'), undefined);
	assert.ok(findText(card, 'Undo autofix'));
	for (const cb of listeners.get('win:message')) {
		cb({ data: { type: 'autofixState', title: null } });
	}
	assert.equal(card.hidden, true);
});
