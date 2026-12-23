import type { ModuleStartOptions, MotionSample, PreviewResult, TrajectorySample, WheelStart } from './schema.ts';

export const WHEEL_STARTS: ReadonlyArray<[WheelStart, string, string]> = [
	['FORWARD', 'Fwd', 'Every wheel straight ahead'],
	['SIDEWAYS', 'Side', 'Every wheel sideways'],
	['TANGENT', 'Turn', 'Ready to turn in place'],
	['X', 'X', 'Locked in an X'],
	['CUSTOM', 'Custom', 'Your own angles'],
];

/** The wheel start to use from a saved or posted value, or straight ahead when it can't be used. */
export function normalizeModuleStart(value: unknown): ModuleStartOptions {
	const start = (value ?? {}) as Partial<ModuleStartOptions>;
	const preset = WHEEL_STARTS.some(([name]) => name === start.preset) ? start.preset! : 'FORWARD';
	const list = (values: unknown) =>
		Array.isArray(values) && values.length === 4 && values.every((v) => Number.isFinite(v))
			? (values as number[])
			: null;
	if (preset !== 'CUSTOM') return { preset, angles: [], speeds: [] };
	return { preset, angles: list(start.angles) ?? [0, 0, 0, 0], speeds: list(start.speeds) ?? [] };
}

const wrapAngle = (radians: number) => Math.atan2(Math.sin(radians), Math.cos(radians));

/** `samples` for one segment at the point where `key` reaches `value`, or null outside them. */
function sampleWhere(
	samples: readonly MotionSample[],
	segmentId: string,
	key: 'timestampSeconds' | 'progressMeters',
	value: number,
): MotionSample | null {
	let previous: MotionSample | null = null;
	for (const next of samples) {
		if (next.segmentId !== segmentId) continue;
		const to = next[key];
		if (to === null) continue;
		if (to >= value - 1e-6) {
			if (!previous) return to - value < 1e-3 ? next : null;
			const from = previous[key]!;
			const t = to - from > 1e-9 ? (value - from) / (to - from) : 1;
			const lerp = (a: number, b: number) => a + (b - a) * t;
			return {
				segmentId,
				timestampSeconds: lerp(previous.timestampSeconds, next.timestampSeconds),
				x: lerp(previous.x, next.x),
				y: lerp(previous.y, next.y),
				headingRadians: previous.headingRadians + wrapAngle(next.headingRadians - previous.headingRadians) * t,
				speedMetersPerSec: lerp(previous.speedMetersPerSec, next.speedMetersPerSec),
				omegaRadiansPerSec: lerp(previous.omegaRadiansPerSec, next.omegaRadiansPerSec),
				progressMeters:
					previous.progressMeters !== null && next.progressMeters !== null
						? lerp(previous.progressMeters, next.progressMeters)
						: null,
			};
		}
		previous = next;
	}
	return null;
}

export const motionAtTime = (samples: readonly MotionSample[], segmentId: string, seconds: number) =>
	sampleWhere(samples, segmentId, 'timestampSeconds', seconds);

export const motionAtDistance = (samples: readonly MotionSample[], segmentId: string, meters: number) =>
	sampleWhere(samples, segmentId, 'progressMeters', meters);

export interface MotionError {
	/** Meters between where the robot was and where it was expected. */
	distance: number;
	/** Heading error, signed, in degrees. */
	degrees: number;
}

/** How far `actual` is from `expected`, or null when nothing was expected there. */
export function motionError(actual: TrajectorySample, expected: MotionSample | null): MotionError | null {
	if (!expected) return null;
	return {
		distance: Math.hypot(actual.x - expected.x, actual.y - expected.y),
		degrees: (wrapAngle(actual.headingRadians - expected.headingRadians) * 180) / Math.PI,
	};
}

export interface MotionRow {
	segmentId: string;
	/** Drive and turn as the plan times them, then as predicted, then as simulated: seconds, or null if never. */
	planned: number;
	expected: number | null;
	actual: number | null;
	/** "Crosses at 0.88 s, settles at 1.06 s", or the end speeds for a moving finish. */
	finish: string;
}

/** One line per segment comparing the plan, the prediction and the run. */
export function motionRows(result: PreviewResult): MotionRow[] {
	return (result.motion?.timings ?? []).map((t) => {
		const seconds = (value: number | null) => (value === null ? 'never' : `${value.toFixed(2)} s`);
		const speed = (value: number | null) => (value === null ? '-' : value.toFixed(1));
		// Driving starts once the plan is ready; the request can be earlier.
		const start = t.firstCommandSeconds ?? 0;
		return {
			segmentId: t.segmentId,
			planned: t.plannedSeconds,
			expected: t.expectedSeconds,
			actual: t.completedSeconds === null ? null : t.completedSeconds - start,
			finish:
				t.requestedEndSpeed > 0
					? `Asked to finish at ${speed(t.requestedEndSpeed)} m/s, expected ${speed(t.expectedEndSpeed)}, got ${speed(t.endSpeed)}`
					: `Reaches the end at ${seconds(t.finishReachedSeconds)}, settled at ${seconds(t.completedSeconds)}`,
		};
	});
}
