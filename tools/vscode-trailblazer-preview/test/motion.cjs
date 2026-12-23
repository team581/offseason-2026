const test = require('node:test');
const assert = require('node:assert/strict');
const { motionAtDistance, motionAtTime, motionError, motionRows, normalizeModuleStart } = require('../motion.ts');

const sample = (segmentId, timestampSeconds, x, headingRadians, progressMeters) => ({
	segmentId,
	timestampSeconds,
	x,
	y: 0,
	headingRadians,
	speedMetersPerSec: 1,
	omegaRadiansPerSec: 0,
	progressMeters,
});

const EXPECTED = [
	sample('out', 0, 0, 0, 0),
	sample('out', 1, 1, 3.1, 1),
	sample('out', 2, 2, -3.1, 2),
	sample('back', 2, 5, 0, 2),
	sample('back', 3, 4, 0, 3),
];

void test('expected motion is looked up at the same time and the same distance within one segment', () => {
	assert.equal(motionAtTime(EXPECTED, 'out', 0.5).x, 0.5);
	assert.equal(motionAtTime(EXPECTED, 'back', 2.5).x, 4.5);
	assert.equal(motionAtDistance(EXPECTED, 'out', 1.25).x, 1.25);
	assert.equal(motionAtTime(EXPECTED, 'out', 5), null);
	assert.equal(motionAtTime(EXPECTED, 'back', 1), null);
	// Live predictions have no distance.
	assert.equal(motionAtDistance([sample('out', 0, 0, 0, null)], 'out', 0), null);
});

void test('headings are compared the short way around', () => {
	const middle = motionAtTime(EXPECTED, 'out', 1.5);
	assert.ok(Math.abs(Math.cos(middle.headingRadians) + 1) < 1e-6);
	const error = motionError({ x: 1.5, y: 0.03, headingRadians: -Math.PI + 0.1 }, middle);
	assert.ok(Math.abs(error.distance - 0.03) < 1e-9);
	assert.ok(Math.abs(error.degrees - 5.73) < 0.01);
	assert.equal(motionError({ x: 0, y: 0, headingRadians: 0 }, null), null);
});

void test('a waiting plan does not count against the driving time, and a finish crossing is not a finish', () => {
	const timing = {
		segmentId: 'stop',
		requestedAtSeconds: 0,
		planReadySeconds: 0.1,
		firstCommandSeconds: 0.1,
		firstMovementSeconds: 0.12,
		finishReachedSeconds: 1.0,
		positionSettledSeconds: 1.1,
		headingSettledSeconds: 1.1,
		completedSeconds: 1.2,
		plannedSeconds: 1.0,
		expectedSeconds: 1.1,
		requestedEndSpeed: 0,
		expectedEndSpeed: 0,
		endSpeed: 0,
	};
	const moving = { ...timing, segmentId: 'pass', requestedEndSpeed: 1.5, expectedEndSpeed: 1.62, endSpeed: null };
	const [stop, pass] = motionRows({ motion: { timings: [timing, moving] } });
	assert.ok(Math.abs(stop.actual - 1.1) < 1e-9);
	assert.equal(stop.finish, 'Reaches the end at 1.00 s, settled at 1.20 s');
	assert.equal(pass.finish, 'Asked to finish at 1.5 m/s, expected 1.6, got -');
	// Results from an older worker have no motion.
	assert.deepEqual(motionRows({}), []);
});

void test('a wheel start that cannot be used falls back to straight ahead', () => {
	const ahead = { preset: 'FORWARD', angles: [], speeds: [] };
	assert.deepEqual(normalizeModuleStart(null), ahead);
	assert.deepEqual(normalizeModuleStart({ preset: 'DIAGONAL' }), ahead);
	assert.deepEqual(normalizeModuleStart({ preset: 'X', angles: [1, 2, 3, 4] }), { ...ahead, preset: 'X' });
	assert.deepEqual(normalizeModuleStart({ preset: 'CUSTOM', angles: [1, 2] }), {
		preset: 'CUSTOM',
		angles: [0, 0, 0, 0],
		speeds: [],
	});
	assert.deepEqual(normalizeModuleStart({ preset: 'CUSTOM', angles: [1, 2, 3, 4], speeds: [1, 1, 1, 1] }), {
		preset: 'CUSTOM',
		angles: [1, 2, 3, 4],
		speeds: [1, 1, 1, 1],
	});
});
