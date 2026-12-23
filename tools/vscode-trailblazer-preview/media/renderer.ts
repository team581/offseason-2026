import {
	FIELD_2026_CONFIG,
	type AlignOptions,
	type AlignSummary,
	type FieldCalibration,
	type AppliedDisturbanceEntry,
	type AutofixCandidate,
	type CameraViewport,
	type ClipEntry,
	type DisturbanceEvent,
	type DisturbanceKind,
	type MotionSample,
	type PreviewResult,
	type RobotFootprint,
	type TrajectorySample,
	type WaypointEntry,
	easeOutQuint,
	fieldCalibration,
	heatmapColor,
	sampleTrajectoryAtTime,
} from '../schema.ts';
import { motionAtTime } from '../motion.ts';

export const CAMERA_TRANSITION_MS = 280;
export const PATH_REVEAL_MS = 650;
export const EDIT_ZOOM_HOLD_MS = 2000;

export const WAYPOINT_PALETTE = {
	stroke: '#ff891f',
	fill: 'rgba(255, 137, 31, 0.16)',
	arrow: '#38bdf8',
	wedgeFill: 'rgba(56, 189, 248, 0.36)',
	wedgeStroke: 'rgba(56, 189, 248, 0.90)',
	highlightHalo: 'rgba(255, 137, 31, 0.9)',
} as const;

export interface WaypointGlyphGeometry {
	x: number;
	y: number;
	radiusMeters: number;
	hasArrow: boolean;
	arrowAngleRadians: number | null;
	arrowLengthMeters: number;
	hasToleranceWedge: boolean;
	wedgeStartRadians: number | null;
	wedgeEndRadians: number | null;
	strokeColor: string;
	fillColor: string;
	arrowColor: string;
	wedgeFillColor: string;
	isHighlighted: boolean;
}

/**
 * Computes the exact geometric and high-contrast color primitives for a waypoint glyph:
 * - Bright orange positional marks and cyan rotation marks
 * - Outer circle of radius `withinMeters`
 * - Center dot at `(x, y)`
 * - Interior heading arrow along `targetHeadingRadians` (when `hasHeadingTarget` is true)
 * - Triangular rotational tolerance wedge `[theta - tol, theta + tol]` when `headingToleranceRadians` is set
 */
export function describeWaypointGlyph(wp: WaypointEntry, isHighlighted = false): WaypointGlyphGeometry {
	const radiusMeters = Math.max(0.03, wp.withinMeters);
	const hasArrow = wp.hasHeadingTarget && wp.targetHeadingRadians !== null && Number.isFinite(wp.targetHeadingRadians);
	const arrowAngleRadians = hasArrow ? wp.targetHeadingRadians : null;
	const arrowLengthMeters = hasArrow ? Math.max(0.12, Math.min(0.35, radiusMeters * 0.85)) : 0;
	const hasToleranceWedge =
		hasArrow &&
		wp.headingToleranceRadians !== null &&
		Number.isFinite(wp.headingToleranceRadians) &&
		wp.headingToleranceRadians > 0;
	const wedgeStartRadians =
		hasToleranceWedge && arrowAngleRadians !== null && wp.headingToleranceRadians !== null
			? arrowAngleRadians - wp.headingToleranceRadians
			: null;
	const wedgeEndRadians =
		hasToleranceWedge && arrowAngleRadians !== null && wp.headingToleranceRadians !== null
			? arrowAngleRadians + wp.headingToleranceRadians
			: null;

	const palette = WAYPOINT_PALETTE;

	return {
		x: wp.x,
		y: wp.y,
		radiusMeters,
		hasArrow,
		arrowAngleRadians,
		arrowLengthMeters,
		hasToleranceWedge,
		wedgeStartRadians,
		wedgeEndRadians,
		strokeColor: palette.stroke,
		fillColor: palette.fill,
		arrowColor: palette.arrow,
		wedgeFillColor: palette.wedgeFill,
		isHighlighted,
	};
}

export interface ScreenTransform {
	widthCssPx: number;
	heightCssPx: number;
	dpr: number;
	scalePxPerMeter: number;
	viewport: CameraViewport;
	toScreenX: (fieldX: number) => number;
	toScreenY: (fieldY: number) => number;
	toFieldX: (screenX: number) => number;
	toFieldY: (screenY: number) => number;
	/** Clockwise rotation of the drawing about the canvas center; screen points must be unrotated first */
	rotationRadians: number;
	/** Maps a pointer position on the canvas to the unrotated canvas pixels the to/from functions use */
	unrotate: (px: number, py: number) => { px: number; py: number };
}

/** Builds the field-meter <-> CSS-pixel screen transform for a canvas and camera viewport. */
export function createScreenTransform(
	widthCssPx: number,
	heightCssPx: number,
	dpr: number,
	viewport: CameraViewport,
	rotationRadians = 0,
): ScreenTransform {
	const w = Math.max(1, widthCssPx);
	const h = Math.max(1, heightCssPx);
	const scaleX = w / Math.max(0.5, viewport.spanX);
	const scaleY = h / Math.max(0.5, viewport.spanY);
	const scalePxPerMeter = Math.min(scaleX, scaleY);
	const cx = w * 0.5;
	const cy = h * 0.5;

	return {
		widthCssPx: w,
		heightCssPx: h,
		dpr: Math.max(1, dpr),
		scalePxPerMeter,
		viewport,
		toScreenX: (fieldX: number) => cx + (fieldX - viewport.centerX) * scalePxPerMeter,
		toScreenY: (fieldY: number) => cy - (fieldY - viewport.centerY) * scalePxPerMeter,
		toFieldX: (screenX: number) => viewport.centerX + (screenX - cx) / scalePxPerMeter,
		toFieldY: (screenY: number) => viewport.centerY - (screenY - cy) / scalePxPerMeter,
		rotationRadians,
		unrotate: (px: number, py: number) => {
			const c = Math.cos(-rotationRadians);
			const s = Math.sin(-rotationRadians);
			const dx = px - cx;
			const dy = py - cy;
			return { px: cx + dx * c - dy * s, py: cy + dx * s + dy * c };
		},
	};
}

/** Hit-tests a CSS pixel click coordinate against the rendered waypoints on the field canvas. */
export function hitTestWaypoint(
	result: PreviewResult | null,
	transform: ScreenTransform,
	screenX: number,
	screenY: number,
): WaypointEntry | null {
	if (!result || result.waypoints.length === 0) return null;
	let bestCenterHit: WaypointEntry | null = null;
	let bestCenterDist = Number.POSITIVE_INFINITY;
	let bestCircleHit: WaypointEntry | null = null;
	let bestCircleDist = Number.POSITIVE_INFINITY;

	for (const wp of result.waypoints) {
		const cx = transform.toScreenX(wp.x);
		const cy = transform.toScreenY(wp.y);
		const distPx = Math.hypot(screenX - cx, screenY - cy);
		const circleRadiusPx = Math.max(12, wp.withinMeters * transform.scalePxPerMeter);

		if (distPx <= 14 && distPx < bestCenterDist) {
			bestCenterDist = distPx;
			bestCenterHit = wp;
		}
		if (distPx <= circleRadiusPx && distPx < bestCircleDist) {
			bestCircleDist = distPx;
			bestCircleHit = wp;
		}
	}
	return bestCenterHit ?? bestCircleHit;
}

export interface PickPreviewState {
	kind: DisturbanceKind;
	x: number;
	y: number;
	headingRadians: number;
	targetX?: number;
	targetY?: number;
}

/** Where the driver presses auto align, and the start-position sweep, drawn on the field. */
export interface AlignOverlay {
	summary: AlignSummary;
	options: AlignOptions;
	/** Field position of the press while it is being dragged */
	pressDrag: { x: number; y: number } | null;
}

/** Color of each live-start preview state, on the timeline lane and the sidebar */
export const ALIGN_STATE_COLORS: Record<string, string> = {
	PLANNING: '#a78bfa',
	TO_STOP: '#f59e0b',
	FINAL: '#38bdf8',
	DONE: '#22c55e',
};

/** Sweep cell size in meters, matching LiveStartPreview's grid */
const SWEEP_STEP_METERS = 0.3;
const PRESS_COLOR = '#f59e0b';

/** Converts a point in an approach frame (origin at the final pose, +x along the approach) to field meters. */
export function approachToField(frame: { x: number; y: number; headingRadians: number }, lx: number, ly: number) {
	const c = Math.cos(frame.headingRadians);
	const s = Math.sin(frame.headingRadians);
	return { x: frame.x + lx * c - ly * s, y: frame.y + lx * s + ly * c };
}

/** Converts field meters to a point in an approach frame. */
export function fieldToApproach(frame: { x: number; y: number; headingRadians: number }, x: number, y: number) {
	const c = Math.cos(frame.headingRadians);
	const s = Math.sin(frame.headingRadians);
	const dx = x - frame.x;
	const dy = y - frame.y;
	return { x: dx * c + dy * s, y: -dx * s + dy * c };
}

/** Draws the sweep heatmap (time to align from each start cell) and the press robot with its entry speed. */
export function drawAlignOverlay(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	overlay: AlignOverlay,
	footprint: RobotFootprint,
) {
	const { summary, options, pressDrag } = overlay;
	const frame = summary.approachFrame;
	const timed = summary.sweep.filter((c) => c.alignedSeconds !== null).map((c) => c.alignedSeconds!);
	if (summary.sweep.length > 0) {
		const lo = Math.min(...timed);
		const hi = Math.max(...timed);
		const half = SWEEP_STEP_METERS / 2;
		ctx.save();
		for (const cell of summary.sweep) {
			const corners = [
				[cell.x - half, cell.y - half],
				[cell.x + half, cell.y - half],
				[cell.x + half, cell.y + half],
				[cell.x - half, cell.y + half],
			].map(([lx, ly]) => approachToField(frame, lx, ly));
			ctx.beginPath();
			corners.forEach((p, i) => {
				const sx = transform.toScreenX(p.x);
				const sy = transform.toScreenY(p.y);
				if (i === 0) ctx.moveTo(sx, sy);
				else ctx.lineTo(sx, sy);
			});
			ctx.closePath();
			if (cell.alignedSeconds === null) {
				ctx.fillStyle = 'rgba(148, 163, 184, 0.22)';
			} else {
				ctx.globalAlpha = 0.6;
				ctx.fillStyle = heatmapColor(hi > lo ? 1 - (cell.alignedSeconds - lo) / (hi - lo) : 1);
			}
			ctx.fill();
			ctx.globalAlpha = 1;
		}
		ctx.restore();
	}

	// The other placements' runs from the same press, faint
	ctx.save();
	ctx.lineWidth = 1.4;
	for (const run of summary.others) {
		if (run.path.length < 2) continue;
		ctx.strokeStyle = run.alignedSeconds === null ? 'rgba(244, 63, 94, 0.55)' : 'rgba(226, 232, 240, 0.4)';
		ctx.beginPath();
		run.path.forEach((p, i) => {
			if (i === 0) ctx.moveTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
			else ctx.lineTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
		});
		ctx.stroke();
	}
	ctx.restore();

	drawAlignInstanceMarkers(ctx, transform, summary);

	const start = pressDrag
		? { x: pressDrag.x, y: pressDrag.y, headingRadians: summary.start.headingRadians }
		: summary.start;
	ctx.save();
	ctx.strokeStyle = PRESS_COLOR;
	ctx.fillStyle = 'rgba(245, 158, 11, 0.12)';
	ctx.lineWidth = 1.6;
	ctx.setLineDash([4, 3]);
	drawRobotFootprintWithIntake(ctx, transform, start.x, start.y, start.headingRadians, footprint, false);
	ctx.restore();

	const tip = alignVelocityTip(frame, start, options);
	if (tip) {
		const tipX = transform.toScreenX(tip.x);
		const tipY = transform.toScreenY(tip.y);
		drawScreenArrow(ctx, transform.toScreenX(start.x), transform.toScreenY(start.y), tipX, tipY, PRESS_COLOR, 2, 8);
		// Hollow handle at the tip: drag it to set the entry speed and aim
		ctx.save();
		ctx.beginPath();
		ctx.arc(tipX, tipY, VELOCITY_HANDLE_RADIUS_PX, 0, Math.PI * 2);
		ctx.fillStyle = 'rgba(17, 13, 13, 0.85)';
		ctx.fill();
		ctx.lineWidth = 2;
		ctx.strokeStyle = PRESS_COLOR;
		ctx.stroke();
		ctx.restore();
	}
}

const INSTANCE_MARKER_RADIUS_PX = 9;

/** Draws a selectable marker at every placement of the target, with its name. */
function drawAlignInstanceMarkers(ctx: CanvasRenderingContext2D, transform: ScreenTransform, summary: AlignSummary) {
	if (summary.instances.length < 2) return;
	ctx.save();
	ctx.font = '600 10px ui-sans-serif, system-ui, sans-serif';
	ctx.textAlign = 'center';
	ctx.textBaseline = 'middle';
	for (const instance of summary.instances) {
		const x = transform.toScreenX(instance.pose.x);
		const y = transform.toScreenY(instance.pose.y);
		const selected = instance.name === summary.instance;
		ctx.beginPath();
		ctx.arc(x, y, INSTANCE_MARKER_RADIUS_PX, 0, Math.PI * 2);
		ctx.fillStyle = selected ? '#ff891f' : 'rgba(15, 23, 42, 0.78)';
		ctx.fill();
		ctx.lineWidth = 1.5;
		ctx.strokeStyle = selected ? '#ffffff' : 'rgba(255, 137, 31, 0.85)';
		ctx.stroke();
		ctx.fillStyle = selected ? '#111827' : '#f8fafc';
		ctx.save();
		ctx.translate(x, y);
		// Labels stay upright when the view is rotated
		ctx.rotate(-transform.rotationRadians);
		ctx.fillText(instance.name, 0, 0.5);
		ctx.restore();
	}
	ctx.restore();
}

/** Returns the placement whose marker is under (px, py), in unrotated canvas pixels. */
export function hitTestAlignInstance(summary: AlignSummary, transform: ScreenTransform, px: number, py: number) {
	if (summary.instances.length < 2) return null;
	return (
		summary.instances.find(
			(i) =>
				Math.hypot(px - transform.toScreenX(i.pose.x), py - transform.toScreenY(i.pose.y)) <=
				INSTANCE_MARKER_RADIUS_PX + 3,
		) ?? null
	);
}

/** Seconds of travel the press velocity arrow shows: its length is speed times this */
const VELOCITY_ARROW_SECONDS = 0.35;
const VELOCITY_HANDLE_RADIUS_PX = 5;
/** Fastest entry speed the velocity handle can set (m/s) */
export const MAX_PRESS_SPEED_METERS_PER_SEC = 5;

type PoseLike = { x: number; y: number };

/** Field position of the press velocity arrow's tip, or null when the press is (nearly) still. */
export function alignVelocityTip(
	frame: PoseLike,
	start: PoseLike,
	options: Pick<AlignOptions, 'speedMetersPerSec' | 'speedAngleDegrees'>,
): { x: number; y: number } | null {
	if (options.speedMetersPerSec <= 0.05) return null;
	const toTarget = Math.atan2(frame.y - start.y, frame.x - start.x);
	const angle = toTarget + (options.speedAngleDegrees * Math.PI) / 180;
	const len = options.speedMetersPerSec * VELOCITY_ARROW_SECONDS;
	return { x: start.x + Math.cos(angle) * len, y: start.y + Math.sin(angle) * len };
}

/**
 * The press speed and aim that put the arrow's tip at field point (x, y). Aim is measured from the
 * line toward the target, the way LiveStartPreview applies it.
 */
export function alignVelocityFromPoint(
	frame: PoseLike,
	start: PoseLike,
	x: number,
	y: number,
): { speedMetersPerSec: number; speedAngleDegrees: number } {
	const dx = x - start.x;
	const dy = y - start.y;
	const speed = Math.min(MAX_PRESS_SPEED_METERS_PER_SEC, Math.hypot(dx, dy) / VELOCITY_ARROW_SECONDS);
	const rounded = Math.round(speed * 20) / 20;
	if (rounded <= 0.05) return { speedMetersPerSec: 0, speedAngleDegrees: 0 };
	const toTarget = Math.atan2(frame.y - start.y, frame.x - start.x);
	let aim = ((Math.atan2(dy, dx) - toTarget) * 180) / Math.PI;
	aim = ((((aim + 180) % 360) + 360) % 360) - 180;
	return { speedMetersPerSec: rounded, speedAngleDegrees: Math.round(aim) };
}

/** Hit-tests the press velocity arrow's tip handle. */
export function hitTestAlignVelocity(
	summary: AlignSummary,
	options: AlignOptions,
	transform: ScreenTransform,
	px: number,
	py: number,
	start: PoseLike = summary.start,
): boolean {
	const tip = alignVelocityTip(summary.approachFrame, start, options);
	if (!tip) return false;
	return Math.hypot(px - transform.toScreenX(tip.x), py - transform.toScreenY(tip.y)) <= VELOCITY_HANDLE_RADIUS_PX + 7;
}

/** Hit-tests the press robot, which can be dragged to move where align is pressed. */
export function hitTestAlignPress(summary: AlignSummary, transform: ScreenTransform, px: number, py: number): boolean {
	const radius = Math.max(12, 0.4 * transform.scalePxPerMeter);
	return Math.hypot(px - transform.toScreenX(summary.start.x), py - transform.toScreenY(summary.start.y)) <= radius;
}

export interface RenderFieldOptions {
	/** Predictions to draw; none when missing. */
	motionLayers?: MotionLayers | null;
	result: PreviewResult | null;
	baselineResult?: PreviewResult | null;
	diffMode?: boolean;
	disturbances?: readonly DisturbanceEvent[];
	selectedDisturbanceId?: string | null;
	pickPreview?: PickPreviewState | null;
	/** Outline the start pose, which is what a start offset is dragged from */
	showStartGrab?: boolean;
	/** Live-start press and sweep, when the file declares segment sequences */
	align?: AlignOverlay | null;
	/** Fade the field image back so the heatmap and path stand out */
	fieldFade?: boolean;
	/** Turns the drawing clockwise about the canvas center, for the target's frame */
	viewRotationRadians?: number;
	viewport: CameraViewport;
	revealProgress: number;
	activeTimeSeconds: number | null;
	activeWaypointIndex?: number | null;
	animationClockMs?: number;
	fieldImage: HTMLImageElement | null;
	stale: boolean;
	/** The clicked clip: its bumpers at first contact and deepest, and its obstacle, are drawn on top */
	focusedClipId?: string | null;
	hoveredClipId?: string | null;
	/** A hovered autofix candidate's planned path, drawn dashed over the current one */
	/** The autofix candidate the pointer is over: its path, and its robot where the old clip began. */
	autofixPreview?: Pick<AutofixCandidate, 'path' | 'robot'> | null;
}

export const CLIP_COLOR = '#ef4444';

/** Radius of a clip dot in CSS pixels; the hit area is a little larger. */
const CLIP_DOT_PX = 5;

/** Clips that get a dot: every planned clip, and simulated ones (dimmer, hollow). */
export function clipDots(result: PreviewResult | null): ClipEntry[] {
	return result?.clips ?? [];
}

/** The clip whose dot is under `(screenX, screenY)`, planned clips first. */
export function hitTestClip(
	result: PreviewResult | null,
	transform: ScreenTransform,
	screenX: number,
	screenY: number,
): ClipEntry | null {
	let best: ClipEntry | null = null;
	let bestScore = Number.POSITIVE_INFINITY;
	for (const clip of clipDots(result)) {
		const d = Math.hypot(
			screenX - transform.toScreenX(clip.firstContact.x),
			screenY - transform.toScreenY(clip.firstContact.y),
		);
		if (d > CLIP_DOT_PX + 6) continue;
		const score = d + (clip.kind === 'PLANNED' ? 0 : 4);
		if (score < bestScore) {
			bestScore = score;
			best = clip;
		}
	}
	return best;
}

function traceBumper(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	pose: { x: number; y: number; headingRadians: number },
	footprint: RobotFootprint,
) {
	const halfL = footprint.bumperLengthMeters / 2;
	const halfW = footprint.bumperWidthMeters / 2;
	const c = Math.cos(pose.headingRadians);
	const s = Math.sin(pose.headingRadians);
	ctx.beginPath();
	[
		[halfL, halfW],
		[-halfL, halfW],
		[-halfL, -halfW],
		[halfL, -halfW],
	].forEach(([lx, ly], i) => {
		const sx = transform.toScreenX(pose.x + lx * c - ly * s);
		const sy = transform.toScreenY(pose.y + lx * s + ly * c);
		if (i === 0) ctx.moveTo(sx, sy);
		else ctx.lineTo(sx, sy);
	});
	ctx.closePath();
}

/**
 * Draws each clip: the planned path in red where the bumpers overlap the obstacle, and a red dot at
 * first contact (hollow for the simulated robot). The focused clip also gets its obstacle outlined,
 * a filled bumper at first contact, and an outline at the deepest pose.
 */
export function drawClips(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	result: PreviewResult,
	focusedClipId: string | null,
	hoveredClipId: string | null,
): void {
	const clips = clipDots(result);
	if (clips.length === 0) return;
	ctx.save();
	ctx.lineCap = 'round';
	for (const clip of clips) {
		if (clip.kind !== 'PLANNED' || clip.startProgressMeters === null || clip.endProgressMeters === null) continue;
		const stretch = result.mathPath.sampledPoses.filter(
			(p) => p.segmentId === clip.segmentId && p.s >= clip.startProgressMeters! && p.s <= clip.endProgressMeters!,
		);
		if (stretch.length < 2) continue;
		const trace = () => {
			ctx.beginPath();
			stretch.forEach((p, i) => {
				if (i === 0) ctx.moveTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
				else ctx.lineTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
			});
		};
		// A wide band with red and white dashes, so it never reads as the speed heatmap's red
		ctx.strokeStyle = 'rgba(239, 68, 68, 0.38)';
		ctx.lineWidth = 11;
		trace();
		ctx.stroke();
		ctx.lineCap = 'butt';
		ctx.lineWidth = 3;
		ctx.strokeStyle = 'rgba(255, 255, 255, 0.9)';
		trace();
		ctx.stroke();
		ctx.setLineDash([6, 6]);
		ctx.strokeStyle = CLIP_COLOR;
		trace();
		ctx.stroke();
		ctx.setLineDash([]);
		ctx.lineCap = 'round';
	}

	const focused = clips.find((c) => c.id === focusedClipId) ?? null;
	if (focused) {
		const obstacle = result.keepouts.hardPolygons.find((p) => p.id === focused.obstacleId);
		if (obstacle && obstacle.vertices.length >= 3) {
			ctx.strokeStyle = CLIP_COLOR;
			ctx.lineWidth = 2.5;
			ctx.beginPath();
			obstacle.vertices.forEach((v, i) => {
				if (i === 0) ctx.moveTo(transform.toScreenX(v.x), transform.toScreenY(v.y));
				else ctx.lineTo(transform.toScreenX(v.x), transform.toScreenY(v.y));
			});
			ctx.closePath();
			ctx.stroke();
		}
		ctx.setLineDash([4, 3]);
		ctx.strokeStyle = CLIP_COLOR;
		ctx.lineWidth = 1.5;
		traceBumper(ctx, transform, focused.deepest, result.robotFootprint);
		ctx.stroke();
		ctx.setLineDash([]);
		ctx.fillStyle = 'rgba(239, 68, 68, 0.22)';
		ctx.lineWidth = 2;
		traceBumper(ctx, transform, focused.firstContact, result.robotFootprint);
		ctx.fill();
		ctx.stroke();
	}

	for (const clip of clips) {
		const sx = transform.toScreenX(clip.firstContact.x);
		const sy = transform.toScreenY(clip.firstContact.y);
		const big = clip.id === hoveredClipId || clip.id === focusedClipId;
		const r = big ? CLIP_DOT_PX + 2 : CLIP_DOT_PX;
		ctx.beginPath();
		ctx.arc(sx, sy, r, 0, Math.PI * 2);
		ctx.lineWidth = 2;
		if (clip.kind === 'PLANNED') {
			ctx.fillStyle = CLIP_COLOR;
			ctx.strokeStyle = 'rgba(255, 255, 255, 0.9)';
			ctx.fill();
		} else {
			ctx.fillStyle = 'rgba(17, 13, 13, 0.7)';
			ctx.strokeStyle = CLIP_COLOR;
			ctx.fill();
		}
		ctx.stroke();
	}
	ctx.restore();
}

/** Draws a hovered autofix candidate's path dashed, so the author sees the change before applying it. */
export function drawAutofixPreview(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	candidate: Pick<AutofixCandidate, 'path' | 'robot'>,
	footprint: RobotFootprint,
): void {
	ctx.save();
	ctx.setLineDash([6, 4]);
	ctx.strokeStyle = 'rgba(250, 250, 250, 0.95)';
	ctx.lineWidth = 2;
	const { path, robot } = candidate;
	if (path.length >= 2) {
		ctx.beginPath();
		path.forEach((p, i) => {
			if (i === 0) ctx.moveTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
			else ctx.lineTo(transform.toScreenX(p.x), transform.toScreenY(p.y));
		});
		ctx.stroke();
	}
	// A fix that only changes heading leaves the path where it was, so the bumper is what shows it
	if (robot) {
		ctx.fillStyle = 'rgba(250, 250, 250, 0.12)';
		traceBumper(ctx, transform, robot, footprint);
		ctx.fill();
		ctx.stroke();
	}
	ctx.restore();
}

/** Finds the closest sample on a trajectory to `(fieldX, fieldY)`. */
export function findNearestTrajectorySample(
	result: PreviewResult | null,
	fieldX: number,
	fieldY: number,
): { sample: TrajectorySample; distMeters: number } | null {
	if (!result || result.trajectory.length === 0) return null;
	let best: TrajectorySample | null = null;
	let bestDist = Number.POSITIVE_INFINITY;
	for (const s of result.trajectory) {
		const d = Math.hypot(s.x - fieldX, s.y - fieldY);
		if (d < bestDist) {
			bestDist = d;
			best = s;
		}
	}
	return best ? { sample: best, distMeters: bestDist } : null;
}

/** Computes the field-space anchor & handle endpoint for an applied or authored disturbance. */
export function getDisturbanceEndpoints(applied: AppliedDisturbanceEntry): {
	anchorX: number;
	anchorY: number;
	handleX: number;
	handleY: number;
} {
	const anchorX = applied.beforePose.x;
	const anchorY = applied.beforePose.y;
	if (applied.kind === 'PUSH') {
		const dispNorm = Math.hypot(applied.fieldDxMeters, applied.fieldDyMeters);
		if (dispNorm > 0.03) {
			return {
				anchorX,
				anchorY,
				handleX: anchorX + applied.fieldDxMeters,
				handleY: anchorY + applied.fieldDyMeters,
			};
		}
		// Friction-only push: show velocity impulse scaled by 0.25s so handle remains visible/draggable
		return {
			anchorX,
			anchorY,
			handleX: anchorX + applied.fieldDvxMetersPerSec * 0.25,
			handleY: anchorY + applied.fieldDvyMetersPerSec * 0.25,
		};
	}
	return {
		anchorX,
		anchorY,
		handleX: applied.afterPose.x,
		handleY: applied.afterPose.y,
	};
}

/** Hit-tests canvas pointer coordinates against disturbance handles and anchors. */
export function hitTestDisturbanceGizmo(
	result: PreviewResult | null,
	transform: ScreenTransform,
	screenX: number,
	screenY: number,
): { eventId: string; part: 'handle' | 'anchor' } | null {
	const appliedList = result?.appliedDisturbances ?? [];
	if (appliedList.length === 0) return null;
	for (let i = appliedList.length - 1; i >= 0; i--) {
		const applied = appliedList[i];
		const pts = getDisturbanceEndpoints(applied);
		const hx = transform.toScreenX(pts.handleX);
		const hy = transform.toScreenY(pts.handleY);
		if (Math.hypot(screenX - hx, screenY - hy) <= 12) {
			return { eventId: applied.id, part: 'handle' };
		}
		const ax = transform.toScreenX(pts.anchorX);
		const ay = transform.toScreenY(pts.anchorY);
		if (Math.hypot(screenX - ax, screenY - ay) <= 12) {
			return { eventId: applied.id, part: 'anchor' };
		}
	}
	return null;
}

/**
 * Renders the 2026 field background, keepouts, optional branch diff overlay, analytical PathBuilder
 * manifold, speed-heatmap closed-loop trajectory, swept/active bumper + 2026 max intake footprint,
 * and waypoint glyphs with active highlight animation onto `canvas`.
 */
export function renderFieldCanvas(canvas: HTMLCanvasElement, options: RenderFieldOptions): ScreenTransform {
	const dpr = typeof window !== 'undefined' && window.devicePixelRatio ? window.devicePixelRatio : 1;
	const cssWidth = canvas.clientWidth || canvas.width || 960;
	const cssHeight = canvas.clientHeight || canvas.height || 540;
	const targetBackingW = Math.max(1, Math.round(cssWidth * dpr));
	const targetBackingH = Math.max(1, Math.round(cssHeight * dpr));
	if (canvas.width !== targetBackingW || canvas.height !== targetBackingH) {
		canvas.width = targetBackingW;
		canvas.height = targetBackingH;
	}

	const rotation = options.viewRotationRadians ?? 0;
	const transform = createScreenTransform(cssWidth, cssHeight, dpr, options.viewport, rotation);
	const ctx = canvas.getContext('2d');
	if (!ctx) return transform;

	ctx.save();
	ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
	ctx.imageSmoothingEnabled = true;
	ctx.imageSmoothingQuality = 'high';

	const result = options.result;
	ctx.fillStyle = '#110d0d';
	ctx.fillRect(0, 0, cssWidth, cssHeight);
	if (rotation !== 0) {
		ctx.translate(cssWidth / 2, cssHeight / 2);
		ctx.rotate(rotation);
		ctx.translate(-cssWidth / 2, -cssHeight / 2);
	}

	// 1. High-resolution AdvantageScope field image (wall-blue calibration) for the result's season
	drawFieldBackdrop(
		ctx,
		transform,
		cssWidth,
		cssHeight,
		options.fieldImage,
		options.stale,
		fieldCalibration(result?.field),
		options.fieldFade ?? false,
		rotation !== 0,
	);

	if (!result) {
		ctx.restore();
		return transform;
	}

	const reveal = easeOutQuint(options.revealProgress);
	const clockMs = options.animationClockMs ?? 0;

	// 2. Keepout Polygons (K_margin dashed + K_hard solid)
	drawKeepoutPolygons(ctx, transform, result.keepouts);

	// 2b. Auto align sweep heatmap and press robot, under the path
	if (options.align) {
		drawAlignOverlay(ctx, transform, options.align, result.robotFootprint);
	}

	// 3. Git Branch Diff / Undisturbed Baseline Overlay
	if (options.baselineResult && (options.diffMode || (result.appliedDisturbances?.length ?? 0) > 0)) {
		drawBaselineDiffOverlay(ctx, transform, options.baselineResult);
	}

	// 4. Raw Waypoint Polyline
	drawWaypointPolyline(ctx, transform, result);

	// 5. Swept Bumper + 2026 Intake Footprint Envelope along the revealed trajectory
	const footprint = result.robotFootprint;
	const maxRevealTime = result.totalDurationSeconds * reveal;
	drawSweptFootprints(ctx, transform, result.trajectory, footprint, maxRevealTime);

	// 6. Mathematical Path Outcome (PathBuilder analytical lines + fillets)
	const maxRevealS = result.mathPath.totalLengthMeters * reveal;
	drawMathPath(ctx, transform, result.mathPath, maxRevealS, 1);

	// 7. Real Closed-Loop Trajectory colored as a continuous speed/pace heatmap
	drawHeatmapTrajectory(ctx, transform, result.trajectory, maxRevealTime, 3.5, 1);

	// 7b. Start-offset PathBuilder Geometries
	if (result.replannedPaths && result.replannedPaths.length > 0) {
		drawReplannedPaths(ctx, transform, result.replannedPaths, maxRevealTime);
	}

	// 7c. What each segment was expected to do, over what the simulated robot did
	const motionTime =
		options.revealProgress < 1 ? maxRevealTime : (options.activeTimeSeconds ?? result.totalDurationSeconds);
	if (result.motion && options.motionLayers) {
		drawMotionLayers(ctx, transform, result, options.motionLayers, motionTime);
	}

	// 8. Waypoint Glyphs (animated active highlight)
	for (const wp of result.waypoints) {
		const isHighlighted = options.activeWaypointIndex === wp.index;
		drawWaypointGlyph(ctx, transform, wp, reveal, isHighlighted, clockMs);
	}

	// 8b. Disturbance Overlays (Push Vectors, Vision Jumps, Start Offsets) & Gizmos
	if (result.appliedDisturbances && result.appliedDisturbances.length > 0) {
		drawDisturbanceOverlays(
			ctx,
			transform,
			result.appliedDisturbances,
			footprint,
			options.selectedDisturbanceId ?? null,
			maxRevealTime,
			options.disturbances,
		);
	}

	// 8c. Start pose outline, the handle for dragging out a start offset (the press robot replaces it for align)
	if (options.showStartGrab && !options.align) {
		const start = (options.baselineResult ?? result).startPose;
		ctx.save();
		ctx.strokeStyle = 'rgba(232, 121, 249, 0.9)';
		ctx.fillStyle = 'rgba(232, 121, 249, 0.1)';
		ctx.lineWidth = 1.4;
		ctx.setLineDash([3, 3]);
		drawRobotFootprintWithIntake(ctx, transform, start.x, start.y, start.headingRadians, footprint, false);
		ctx.restore();
	}

	// 9. Active Robot Bumper + 2026 Max Intake Extension Footprint at current timeline timestamp
	const displayTime =
		options.revealProgress < 1 ? maxRevealTime : (options.activeTimeSeconds ?? result.totalDurationSeconds);
	const activeSample = sampleTrajectoryAtTime(result.trajectory, displayTime);
	const poseToDraw = activeSample
		? { x: activeSample.x, y: activeSample.y, headingRadians: activeSample.headingRadians }
		: {
				x: result.startPose.x,
				y: result.startPose.y,
				headingRadians: result.startPose.headingRadians,
			};

	drawRobotFootprintWithIntake(ctx, transform, poseToDraw.x, poseToDraw.y, poseToDraw.headingRadians, footprint, true);
	drawCollisionRingIfNegative(ctx, transform, activeSample, poseToDraw, footprint);

	// 9b. Clips over everything but the pick preview, so a clip is never hidden by the robot
	drawClips(ctx, transform, result, options.focusedClipId ?? null, options.hoveredClipId ?? null);
	if (options.autofixPreview) {
		drawAutofixPreview(ctx, transform, options.autofixPreview, footprint);
	}

	// 10. Interactive Pick / Drag Preview
	if (options.pickPreview) {
		drawPickPreview(ctx, transform, options.pickPreview, footprint);
	}

	ctx.restore();
	return transform;
}

/** Draws the dark canvas background, 2026 field image (or 1m calibration grid), and perimeter border. */
export function drawFieldBackdrop(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	widthCssPx: number,
	heightCssPx: number,
	fieldImage: HTMLImageElement | null,
	stale = false,
	cfg: FieldCalibration = FIELD_2026_CONFIG,
	fade = false,
	skipClear = false,
): void {
	if (!skipClear) {
		ctx.fillStyle = '#110d0d';
		ctx.fillRect(0, 0, widthCssPx, heightCssPx);
	}

	const originScreenX = transform.toScreenX(0);
	const originScreenY = transform.toScreenY(0);
	const fieldEndScreenX = transform.toScreenX(cfg.fieldLengthMeters);
	const fieldEndScreenY = transform.toScreenY(cfg.fieldWidthMeters);

	if (fieldImage && fieldImage.complete && fieldImage.naturalWidth > 0) {
		const [leftPx, topPx] = cfg.topLeft;
		const [rightPx, bottomPx] = cfg.bottomRight;
		const pxPerMeterX = (rightPx - leftPx) / cfg.fieldLengthMeters;
		const pxPerMeterY = (bottomPx - topPx) / cfg.fieldWidthMeters;

		ctx.save();
		ctx.translate(originScreenX, originScreenY);
		ctx.scale(-transform.scalePxPerMeter / pxPerMeterX, -transform.scalePxPerMeter / pxPerMeterY);
		ctx.globalAlpha = fade ? 0.2 : stale ? 0.55 : 0.88;
		if (fade) ctx.filter = 'grayscale(1)';
		ctx.drawImage(fieldImage, -rightPx, -topPx);
		ctx.restore();
	} else {
		ctx.save();
		ctx.strokeStyle = 'rgba(182, 168, 167, 0.12)';
		ctx.lineWidth = 1;
		for (let xm = 0; xm <= cfg.fieldLengthMeters; xm += 1.0) {
			const sx = transform.toScreenX(xm);
			ctx.beginPath();
			ctx.moveTo(sx, fieldEndScreenY);
			ctx.lineTo(sx, originScreenY);
			ctx.stroke();
		}
		for (let ym = 0; ym <= cfg.fieldWidthMeters; ym += 1.0) {
			const sy = transform.toScreenY(ym);
			ctx.beginPath();
			ctx.moveTo(originScreenX, sy);
			ctx.lineTo(fieldEndScreenX, sy);
			ctx.stroke();
		}
		ctx.restore();
	}

	ctx.save();
	ctx.strokeStyle = 'rgba(182, 168, 167, 0.45)';
	ctx.lineWidth = 1.25;
	ctx.strokeRect(originScreenX, fieldEndScreenY, fieldEndScreenX - originScreenX, originScreenY - fieldEndScreenY);
	ctx.restore();
}

/** Draws K_margin (dashed) and K_hard (filled solid) keepout polygons. */
export function drawKeepoutPolygons(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	keepouts: PreviewResult['keepouts'],
): void {
	ctx.save();
	ctx.setLineDash([4, 4]);
	ctx.strokeStyle = 'rgba(244, 63, 94, 0.42)';
	ctx.lineWidth = 1;
	for (const poly of keepouts.marginPolygons) {
		if (poly.vertices.length < 3) continue;
		ctx.beginPath();
		poly.vertices.forEach((v, idx) => {
			const sx = transform.toScreenX(v.x);
			const sy = transform.toScreenY(v.y);
			if (idx === 0) ctx.moveTo(sx, sy);
			else ctx.lineTo(sx, sy);
		});
		ctx.closePath();
		ctx.stroke();
	}

	ctx.setLineDash([]);
	ctx.fillStyle = 'rgba(244, 63, 94, 0.14)';
	ctx.strokeStyle = 'rgba(244, 63, 94, 0.65)';
	ctx.lineWidth = 1.25;
	for (const poly of keepouts.hardPolygons) {
		if (poly.vertices.length < 3) continue;
		ctx.beginPath();
		poly.vertices.forEach((v, idx) => {
			const sx = transform.toScreenX(v.x);
			const sy = transform.toScreenY(v.y);
			if (idx === 0) ctx.moveTo(sx, sy);
			else ctx.lineTo(sx, sy);
		});
		ctx.closePath();
		ctx.fill();
		ctx.stroke();
	}
	ctx.restore();
}

/** Draws the dashed raw waypoint polyline connecting startPose to each waypoint. */
export function drawWaypointPolyline(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	result: PreviewResult,
): void {
	if (result.waypoints.length === 0) return;
	ctx.save();
	ctx.setLineDash([5, 5]);
	ctx.strokeStyle = 'rgba(182, 168, 167, 0.42)';
	ctx.lineWidth = 1.2;
	ctx.beginPath();
	ctx.moveTo(transform.toScreenX(result.startPose.x), transform.toScreenY(result.startPose.y));
	for (const wp of result.waypoints) {
		ctx.lineTo(transform.toScreenX(wp.x), transform.toScreenY(wp.y));
	}
	ctx.stroke();
	ctx.restore();
}

/** Draws evenly strided swept robot + intake footprints along the trajectory up to `maxRevealTime`. */
export function drawSweptFootprints(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	trajectory: readonly TrajectorySample[],
	footprint: RobotFootprint,
	maxRevealTime: number,
): void {
	if (trajectory.length === 0) return;
	ctx.save();
	ctx.fillStyle = 'rgba(20, 184, 166, 0.05)';
	ctx.strokeStyle = 'rgba(45, 212, 191, 0.16)';
	ctx.lineWidth = 1;
	const stride = Math.max(1, Math.floor(trajectory.length / 26));
	for (let i = 0; i < trajectory.length; i += stride) {
		const s = trajectory[i];
		if (s.timestampSeconds > maxRevealTime + 1e-6) break;
		drawRobotFootprintWithIntake(ctx, transform, s.x, s.y, s.headingRadians, footprint, false);
	}
	ctx.restore();
}

/** Draws the analytical PathBuilder dashed centerline up to arc length `maxRevealS`. */
export function drawMathPath(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	mathPath: PreviewResult['mathPath'],
	maxRevealS: number,
	alpha = 1,
): void {
	const mathPoses = mathPath.sampledPoses;
	if (mathPoses.length <= 1) return;
	ctx.save();
	ctx.globalAlpha = alpha;
	ctx.strokeStyle = '#38bdf8';
	ctx.lineWidth = 2.0;
	ctx.setLineDash([7, 4]);
	ctx.beginPath();
	let started = false;
	for (const mp of mathPoses) {
		if (mp.s > maxRevealS + 1e-6) break;
		const sx = transform.toScreenX(mp.x);
		const sy = transform.toScreenY(mp.y);
		if (!started) {
			ctx.moveTo(sx, sy);
			started = true;
		} else {
			ctx.lineTo(sx, sy);
		}
	}
	ctx.stroke();
	ctx.restore();
}

/** Draws the closed-loop trajectory colored by speed heatmap up to `maxRevealTime`. */
export function drawHeatmapTrajectory(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	trajectory: readonly TrajectorySample[],
	maxRevealTime: number,
	lineWidth = 3.5,
	alpha = 1,
	tipOverride?: { x: number; y: number; heatmapNormalized: number } | null,
): void {
	if (trajectory.length <= 1) return;
	ctx.save();
	ctx.globalAlpha = alpha;
	ctx.lineCap = 'round';
	ctx.lineJoin = 'round';
	ctx.lineWidth = lineWidth;
	let lastIncluded: TrajectorySample | null = null;
	for (let i = 1; i < trajectory.length; i++) {
		const prev = trajectory[i - 1];
		const curr = trajectory[i];
		if (curr.timestampSeconds > maxRevealTime + 1e-6) {
			lastIncluded = prev;
			break;
		}
		ctx.strokeStyle = heatmapColor(curr.heatmapNormalized);
		ctx.beginPath();
		ctx.moveTo(transform.toScreenX(prev.x), transform.toScreenY(prev.y));
		ctx.lineTo(transform.toScreenX(curr.x), transform.toScreenY(curr.y));
		ctx.stroke();
		lastIncluded = curr;
	}
	if (
		tipOverride &&
		lastIncluded &&
		Math.hypot(tipOverride.x - lastIncluded.x, tipOverride.y - lastIncluded.y) > 1e-4
	) {
		ctx.strokeStyle = heatmapColor(tipOverride.heatmapNormalized);
		ctx.beginPath();
		ctx.moveTo(transform.toScreenX(lastIncluded.x), transform.toScreenY(lastIncluded.y));
		ctx.lineTo(transform.toScreenX(tipOverride.x), transform.toScreenY(tipOverride.y));
		ctx.stroke();
	}
	ctx.restore();
}

/** Which predictions to draw over the simulated robot. */
export interface MotionLayers {
	/** Predicted when each segment started. */
	expected: boolean;
	/** Predicted a few loops before each moment. */
	live: boolean;
}

export const EXPECTED_MOTION_COLOR = '#fafaf9';
export const LIVE_PREDICTION_COLOR = '#c084fc';

/** Draws the predicted paths, and the robot where it was expected to be at `timeSeconds`. */
export function drawMotionLayers(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	result: PreviewResult,
	layers: MotionLayers,
	timeSeconds: number,
): void {
	const motion = result.motion;
	if (!motion) return;
	const shown: [readonly MotionSample[], string, number[]][] = [];
	if (layers.live) shown.push([motion.live, LIVE_PREDICTION_COLOR, [2, 3]]);
	if (layers.expected) shown.push([motion.expected, EXPECTED_MOTION_COLOR, [4, 3]]);
	if (shown.length === 0) return;
	const actual = sampleTrajectoryAtTime(result.trajectory, timeSeconds);
	ctx.save();
	for (const [samples, color, dash] of shown) {
		ctx.strokeStyle = color;
		ctx.lineWidth = 1.4;
		ctx.setLineDash(dash);
		ctx.beginPath();
		let segmentId: string | null = null;
		for (const s of samples) {
			const x = transform.toScreenX(s.x);
			const y = transform.toScreenY(s.y);
			// Each segment is predicted from where the robot really was, so they don't join up.
			if (s.segmentId === segmentId) ctx.lineTo(x, y);
			else ctx.moveTo(x, y);
			segmentId = s.segmentId;
		}
		ctx.stroke();
		const at = actual ? motionAtTime(samples, actual.segmentId, timeSeconds) : null;
		if (at) {
			ctx.fillStyle = 'transparent';
			drawRobotFootprintWithIntake(ctx, transform, at.x, at.y, at.headingRadians, result.robotFootprint, false);
		}
	}
	ctx.restore();
}

/** Draws a dashed red collision warning ring around the robot when clearance is negative. */
export function drawCollisionRingIfNegative(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	sample: TrajectorySample | null,
	pose: { x: number; y: number },
	footprint: RobotFootprint,
): void {
	if (!sample || typeof sample.clearanceMeters !== 'number' || sample.clearanceMeters >= 0) return;
	const rx = transform.toScreenX(pose.x);
	const ry = transform.toScreenY(pose.y);
	const radiusPx = Math.max(
		18,
		Math.hypot(footprint.halfLengthMeters, footprint.halfWidthMeters) * transform.scalePxPerMeter + 4,
	);
	ctx.save();
	ctx.strokeStyle = '#f43f5e';
	ctx.lineWidth = 2.4;
	ctx.setLineDash([4, 3]);
	ctx.beginPath();
	ctx.arc(rx, ry, radiusPx, 0, Math.PI * 2);
	ctx.stroke();
	ctx.restore();
}

export function drawReplannedPaths(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	replannedPaths: NonNullable<PreviewResult['replannedPaths']>,
	maxRevealTime: number,
) {
	ctx.save();
	for (const rp of replannedPaths) {
		if (rp.timestampSeconds > maxRevealTime + 1e-6 || rp.poses.length < 2) continue;
		ctx.strokeStyle = 'rgba(45, 212, 191, 0.85)';
		ctx.lineWidth = 2.0;
		ctx.setLineDash([5, 4]);
		ctx.beginPath();
		rp.poses.forEach((p, idx) => {
			const sx = transform.toScreenX(p.x);
			const sy = transform.toScreenY(p.y);
			if (idx === 0) ctx.moveTo(sx, sy);
			else ctx.lineTo(sx, sy);
		});
		ctx.stroke();

		const origin = rp.poses[0];
		const ox = transform.toScreenX(origin.x);
		const oy = transform.toScreenY(origin.y);
		ctx.setLineDash([]);
		ctx.fillStyle = '#2dd4bf';
		ctx.strokeStyle = '#110d0d';
		ctx.lineWidth = 1.4;
		ctx.beginPath();
		ctx.moveTo(ox, oy - 5.5);
		ctx.lineTo(ox + 5.5, oy);
		ctx.lineTo(ox, oy + 5.5);
		ctx.lineTo(ox - 5.5, oy);
		ctx.closePath();
		ctx.fill();
		ctx.stroke();
	}
	ctx.restore();
}

export function drawDisturbanceOverlays(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	appliedList: readonly AppliedDisturbanceEntry[],
	footprint: RobotFootprint,
	selectedId: string | null,
	maxRevealTime: number,
	authored?: readonly DisturbanceEvent[],
) {
	ctx.save();
	for (const applied of appliedList) {
		/** The same number the sidebar shows beside this disturbance */
		const number = authored ? authored.findIndex((d) => d.id === applied.id) + 1 : 0;
		if (applied.startTimeSeconds > maxRevealTime + 1e-6) continue;
		const isSelected = applied.id === selectedId;
		const color = applied.kind === 'PUSH' ? '#f59e0b' : applied.kind === 'VISION_JUMP' ? '#38bdf8' : '#e879f9';
		const pts = getDisturbanceEndpoints(applied);
		const ax = transform.toScreenX(pts.anchorX);
		const ay = transform.toScreenY(pts.anchorY);
		const hx = transform.toScreenX(pts.handleX);
		const hy = transform.toScreenY(pts.handleY);

		// Ghost robot at beforePose (or afterPose for vision jump)
		ctx.save();
		ctx.strokeStyle = color;
		ctx.fillStyle =
			applied.kind === 'PUSH'
				? 'rgba(245, 158, 11, 0.08)'
				: applied.kind === 'VISION_JUMP'
					? 'rgba(56, 189, 248, 0.09)'
					: 'rgba(232, 121, 249, 0.08)';
		ctx.lineWidth = isSelected ? 1.8 : 1.1;
		ctx.setLineDash([4, 3]);
		drawRobotFootprintWithIntake(
			ctx,
			transform,
			applied.beforePose.x,
			applied.beforePose.y,
			applied.beforePose.headingRadians,
			footprint,
			false,
		);
		if (applied.kind === 'VISION_JUMP') {
			drawRobotFootprintWithIntake(
				ctx,
				transform,
				applied.afterPose.x,
				applied.afterPose.y,
				applied.afterPose.headingRadians,
				footprint,
				false,
			);
		}
		ctx.restore();

		// Vector arrow from anchor to handle
		if (Math.hypot(hx - ax, hy - ay) >= 4) {
			ctx.save();
			if (applied.kind !== 'PUSH') {
				ctx.setLineDash([4, 3]);
			}
			drawScreenArrow(ctx, ax, ay, hx, hy, color, isSelected ? 2.8 : 2.2, 8);
			ctx.restore();
		}

		// Anchor & Handle gizmo nodes
		ctx.save();
		ctx.fillStyle = color;
		ctx.strokeStyle = isSelected ? '#ffffff' : '#110d0d';
		ctx.lineWidth = isSelected ? 2.0 : 1.4;
		ctx.beginPath();
		ctx.arc(ax, ay, isSelected ? 5.2 : 4.0, 0, Math.PI * 2);
		ctx.fill();
		ctx.stroke();

		ctx.fillStyle = '#110d0d';
		ctx.strokeStyle = isSelected ? '#ffffff' : color;
		ctx.lineWidth = isSelected ? 2.4 : 1.8;
		ctx.beginPath();
		ctx.arc(hx, hy, isSelected ? 5.8 : 4.5, 0, Math.PI * 2);
		ctx.fill();
		ctx.stroke();
		ctx.restore();

		if (number > 0) {
			// Tag sits past the arrow tip, away from the path, so it never covers the handle
			const len = Math.hypot(hx - ax, hy - ay) || 1;
			const ux = len >= 4 ? (hx - ax) / len : 0.7;
			const uy = len >= 4 ? (hy - ay) / len : -0.7;
			const tx = hx + ux * 14;
			const ty = hy + uy * 14;
			ctx.save();
			ctx.beginPath();
			ctx.arc(tx, ty, 8, 0, Math.PI * 2);
			ctx.fillStyle = color;
			ctx.fill();
			ctx.lineWidth = isSelected ? 2 : 1.2;
			ctx.strokeStyle = isSelected ? '#ffffff' : '#110d0d';
			ctx.stroke();
			ctx.fillStyle = '#110d0d';
			ctx.font = '700 10px system-ui, -apple-system, sans-serif';
			ctx.textAlign = 'center';
			ctx.textBaseline = 'middle';
			ctx.fillText(String(number), tx, ty + 0.5);
			ctx.restore();
		}
	}
	ctx.restore();
}

function drawPickPreview(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	pick: PickPreviewState,
	footprint: RobotFootprint,
) {
	const color = pick.kind === 'PUSH' ? '#f59e0b' : pick.kind === 'VISION_JUMP' ? '#38bdf8' : '#e879f9';
	ctx.save();
	ctx.strokeStyle = color;
	ctx.fillStyle = 'rgba(56, 189, 248, 0.12)';
	ctx.lineWidth = 1.6;
	ctx.setLineDash([4, 3]);
	drawRobotFootprintWithIntake(ctx, transform, pick.x, pick.y, pick.headingRadians, footprint, false);
	if (pick.targetX !== undefined && pick.targetY !== undefined) {
		if (pick.kind !== 'PUSH') {
			drawRobotFootprintWithIntake(ctx, transform, pick.targetX, pick.targetY, pick.headingRadians, footprint, false);
		}
		ctx.setLineDash([]);
		drawScreenArrow(
			ctx,
			transform.toScreenX(pick.x),
			transform.toScreenY(pick.y),
			transform.toScreenX(pick.targetX),
			transform.toScreenY(pick.targetY),
			color,
			2.5,
			8,
		);
	}
	ctx.restore();
}

export function drawBaselineDiffOverlay(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	baseline: PreviewResult,
) {
	ctx.save();
	if (baseline.trajectory.length > 1) {
		ctx.setLineDash([6, 4]);
		ctx.strokeStyle = 'rgba(242, 226, 224, 0.65)';
		ctx.lineWidth = 2.4;
		ctx.beginPath();
		baseline.trajectory.forEach((s, idx) => {
			const sx = transform.toScreenX(s.x);
			const sy = transform.toScreenY(s.y);
			if (idx === 0) ctx.moveTo(sx, sy);
			else ctx.lineTo(sx, sy);
		});
		ctx.stroke();
	}
	ctx.setLineDash([2, 3]);
	ctx.strokeStyle = 'rgba(242, 226, 224, 0.55)';
	ctx.fillStyle = 'rgba(242, 226, 224, 0.55)';
	ctx.lineWidth = 1.2;
	for (const wp of baseline.waypoints) {
		const cx = transform.toScreenX(wp.x);
		const cy = transform.toScreenY(wp.y);
		const rPx = Math.max(4, wp.withinMeters * transform.scalePxPerMeter);
		ctx.beginPath();
		ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
		ctx.stroke();
		ctx.beginPath();
		ctx.arc(cx, cy, 2.5, 0, Math.PI * 2);
		ctx.fill();
	}
	ctx.restore();
}

/**
 * Draws the robot footprint matching CompTunerConstants wheel center-to-center + 3-inch bumpers
 * and the forward (+X) 2026 maximum intake extension.
 */
export function drawRobotFootprintWithIntake(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	x: number,
	y: number,
	headingRadians: number,
	footprint: RobotFootprint,
	active: boolean,
) {
	const halfL = footprint.halfLengthMeters ?? 0.3556;
	const halfW = footprint.halfWidthMeters ?? 0.37465;
	const wheelHalfX = (footprint.wheelBaseMeters ?? 0.5588) * 0.5;
	const wheelHalfY = (footprint.trackWidthMeters ?? 0.5969) * 0.5;
	const frontIntakeX = footprint.frontIntakeExtentMeters ?? halfL + (footprint.intakeExtensionMeters ?? 0.29972);

	const cos = Math.cos(headingRadians);
	const sin = Math.sin(headingRadians);
	const toWorld = (lx: number, ly: number) => ({
		wx: x + lx * cos - ly * sin,
		wy: y + lx * sin + ly * cos,
	});

	ctx.save();

	const fillBand = (corners: { wx: number; wy: number }[]) => {
		ctx.beginPath();
		corners.forEach((c, idx) => {
			const sx = transform.toScreenX(c.wx);
			const sy = transform.toScreenY(c.wy);
			if (idx === 0) ctx.moveTo(sx, sy);
			else ctx.lineTo(sx, sy);
		});
		ctx.closePath();
		if (active) {
			ctx.fillStyle = 'rgba(112, 27, 53, 0.28)';
			ctx.strokeStyle = 'rgba(112, 27, 53, 0.90)';
			ctx.lineWidth = 1.4;
			ctx.setLineDash([3, 3]);
			ctx.fill();
			ctx.stroke();
			ctx.setLineDash([]);
		} else {
			ctx.fill();
			ctx.stroke();
		}
	};

	// 1. Extensions at full travel: DogLog's sliding parts as full-width bands past the bumper, or
	// without DogLog the Java front intake extension.
	if (footprint.extensions) {
		for (const ext of footprint.extensions) {
			if (ext.depthMeters <= 1e-3) continue;
			if (ext.side === 'front' || ext.side === 'back') {
				const sign = ext.side === 'front' ? 1 : -1;
				const near = sign * halfL;
				const far = sign * (halfL + ext.depthMeters);
				fillBand([toWorld(far, halfW), toWorld(near, halfW), toWorld(near, -halfW), toWorld(far, -halfW)]);
			} else {
				const sign = ext.side === 'left' ? 1 : -1;
				const near = sign * halfW;
				const far = sign * (halfW + ext.depthMeters);
				fillBand([toWorld(halfL, far), toWorld(halfL, near), toWorld(-halfL, near), toWorld(-halfL, far)]);
			}
		}
	} else if (frontIntakeX > halfL + 1e-3) {
		fillBand([
			toWorld(frontIntakeX, wheelHalfY),
			toWorld(halfL, wheelHalfY),
			toWorld(halfL, -wheelHalfY),
			toWorld(frontIntakeX, -wheelHalfY),
		]);
	}

	// 2. Main chassis + bumper perimeter rectangle
	const bumperCorners = [
		toWorld(halfL, halfW),
		toWorld(-halfL, halfW),
		toWorld(-halfL, -halfW),
		toWorld(halfL, -halfW),
	];
	ctx.beginPath();
	bumperCorners.forEach((c, idx) => {
		const sx = transform.toScreenX(c.wx);
		const sy = transform.toScreenY(c.wy);
		if (idx === 0) ctx.moveTo(sx, sy);
		else ctx.lineTo(sx, sy);
	});
	ctx.closePath();

	if (active) {
		ctx.fillStyle = 'rgba(112, 27, 53, 0.72)';
		ctx.strokeStyle = '#701b35';
		ctx.lineWidth = 2.0;
		ctx.fill();
		ctx.stroke();

		// 3. CompTunerConstants swerve module wheel center-to-center markers
		ctx.fillStyle = 'rgba(242, 226, 224, 0.85)';
		for (const [mx, my] of [
			[wheelHalfX, wheelHalfY],
			[wheelHalfX, -wheelHalfY],
			[-wheelHalfX, wheelHalfY],
			[-wheelHalfX, -wheelHalfY],
		]) {
			const wpt = toWorld(mx, my);
			ctx.beginPath();
			ctx.arc(transform.toScreenX(wpt.wx), transform.toScreenY(wpt.wy), 2.2, 0, Math.PI * 2);
			ctx.fill();
		}

		// 4. Robot heading vector
		const rx = transform.toScreenX(x);
		const ry = transform.toScreenY(y);
		const tip = toWorld(halfL * 0.88, 0);
		drawScreenArrow(ctx, rx, ry, transform.toScreenX(tip.wx), transform.toScreenY(tip.wy), '#f2e2e0', 2.0, 6);
	} else {
		ctx.fill();
		ctx.stroke();
	}

	ctx.restore();
}

export function drawWaypointGlyph(
	ctx: CanvasRenderingContext2D,
	transform: ScreenTransform,
	wp: WaypointEntry,
	reveal: number,
	isHighlighted: boolean,
	clockMs: number,
) {
	const glyph = describeWaypointGlyph(wp, isHighlighted);
	const cx = transform.toScreenX(glyph.x);
	const cy = transform.toScreenY(glyph.y);
	const popScale = 0.92 + 0.08 * reveal;
	const rPx = Math.max(4, glyph.radiusMeters * transform.scalePxPerMeter * popScale);
	const isStop = wp.passType === 'STOP';
	const palette = WAYPOINT_PALETTE;

	ctx.save();
	ctx.globalAlpha = Math.max(0.25, reveal);

	// Animated active waypoint highlight pulse halo
	if (isHighlighted) {
		const phase = ((clockMs % 1100) / 1100) * Math.PI * 2;
		const pulseWave = 0.5 + 0.5 * Math.sin(phase);
		const haloRadiusPx = rPx + 4 + 7 * pulseWave;
		ctx.save();
		ctx.beginPath();
		ctx.arc(cx, cy, haloRadiusPx, 0, Math.PI * 2);
		ctx.strokeStyle = palette.highlightHalo;
		ctx.globalAlpha = 0.35 + 0.45 * (1 - pulseWave);
		ctx.lineWidth = 2.5;
		ctx.stroke();
		ctx.restore();
	}

	// 1. Outer withinMeters circle
	ctx.beginPath();
	ctx.arc(cx, cy, rPx, 0, Math.PI * 2);
	ctx.fillStyle = glyph.fillColor;
	ctx.fill();
	ctx.setLineDash(isStop ? [] : [3, 3]);
	ctx.strokeStyle = '#24170d';
	ctx.lineWidth = isHighlighted ? 4.4 : 3.5;
	ctx.stroke();
	ctx.strokeStyle = glyph.strokeColor;
	ctx.lineWidth = isHighlighted ? 2.4 : 1.5;
	ctx.stroke();
	ctx.setLineDash([]);

	// 2. Rotational tolerance sector wedge ("triangle") inside the circle
	if (glyph.hasToleranceWedge && glyph.wedgeStartRadians !== null && glyph.wedgeEndRadians !== null) {
		const wedgeRadiusPx = Math.max(10, rPx * 0.92);
		const canvasStart = -glyph.wedgeEndRadians;
		const canvasEnd = -glyph.wedgeStartRadians;
		ctx.beginPath();
		ctx.moveTo(cx, cy);
		ctx.arc(cx, cy, wedgeRadiusPx, canvasStart, canvasEnd, false);
		ctx.closePath();
		ctx.fillStyle = glyph.wedgeFillColor;
		ctx.fill();
		ctx.strokeStyle = palette.wedgeStroke;
		ctx.lineWidth = 1.1;
		ctx.stroke();
	}

	// 3. Interior heading arrow starting at center dot
	if (glyph.hasArrow && glyph.arrowAngleRadians !== null) {
		const arrowPx = Math.max(12, Math.min(rPx * 0.88, glyph.arrowLengthMeters * transform.scalePxPerMeter));
		const tipX = cx + Math.cos(glyph.arrowAngleRadians) * arrowPx;
		const tipY = cy - Math.sin(glyph.arrowAngleRadians) * arrowPx;
		drawScreenArrow(ctx, cx, cy, tipX, tipY, glyph.arrowColor, 1.9, 5.5);
	}

	// 4. Center dot at exact (x, y)
	ctx.beginPath();
	ctx.arc(cx, cy, isHighlighted ? 5.0 : 3.6, 0, Math.PI * 2);
	ctx.fillStyle = glyph.strokeColor;
	ctx.fill();
	ctx.strokeStyle = isHighlighted ? '#ffffff' : '#110d0d';
	ctx.lineWidth = isHighlighted ? 1.6 : 1.0;
	ctx.stroke();

	ctx.restore();
}

function drawScreenArrow(
	ctx: CanvasRenderingContext2D,
	fromX: number,
	fromY: number,
	toX: number,
	toY: number,
	color: string,
	lineWidth: number,
	headLength: number,
) {
	const dx = toX - fromX;
	const dy = toY - fromY;
	const len = Math.hypot(dx, dy);
	if (len < 1e-3) return;
	const angle = Math.atan2(dy, dx);

	ctx.save();
	ctx.strokeStyle = color;
	ctx.fillStyle = color;
	ctx.lineWidth = lineWidth;
	ctx.beginPath();
	ctx.moveTo(fromX, fromY);
	ctx.lineTo(toX, toY);
	ctx.stroke();

	ctx.beginPath();
	ctx.moveTo(toX, toY);
	ctx.lineTo(toX - headLength * Math.cos(angle - Math.PI / 6), toY - headLength * Math.sin(angle - Math.PI / 6));
	ctx.lineTo(toX - headLength * Math.cos(angle + Math.PI / 6), toY - headLength * Math.sin(angle + Math.PI / 6));
	ctx.closePath();
	ctx.fill();
	ctx.restore();
}

export interface TimelineRenderOptions {
	result: PreviewResult | null;
	hoveredTimeSeconds: number | null;
	pinnedTimeSeconds: number | null;
}

/** Renders the bottom timeline track with speed-heatmap bands and passed-marker ticks. */
export function renderTimelineCanvas(canvas: HTMLCanvasElement, options: TimelineRenderOptions): void {
	const dpr = typeof window !== 'undefined' && window.devicePixelRatio ? window.devicePixelRatio : 1;
	const cssWidth = canvas.clientWidth || canvas.width || 900;
	const cssHeight = canvas.clientHeight || canvas.height || 8;
	const backingW = Math.max(1, Math.round(cssWidth * dpr));
	const backingH = Math.max(1, Math.round(cssHeight * dpr));
	if (canvas.width !== backingW || canvas.height !== backingH) {
		canvas.width = backingW;
		canvas.height = backingH;
	}

	const ctx = canvas.getContext('2d');
	if (!ctx) return;

	ctx.save();
	ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
	ctx.clearRect(0, 0, cssWidth, cssHeight);

	const result = options.result;
	if (!result || result.totalDurationSeconds <= 0 || result.trajectory.length === 0) {
		ctx.restore();
		return;
	}

	const totalT = result.totalDurationSeconds;
	const traj = result.trajectory;

	for (let i = 0; i < traj.length; i++) {
		const s: TrajectorySample = traj[i];
		const nextT = i + 1 < traj.length ? traj[i + 1].timestampSeconds : totalT;
		const x0 = (s.timestampSeconds / totalT) * cssWidth;
		const x1 = Math.max(x0 + 1, (nextT / totalT) * cssWidth);
		ctx.fillStyle = heatmapColor(s.heatmapNormalized);
		ctx.globalAlpha = 0.88;
		ctx.fillRect(x0, 0, x1 - x0, cssHeight);
	}
	ctx.globalAlpha = 1;

	ctx.strokeStyle = '#e879f9';
	ctx.lineWidth = 1.5;
	for (const marker of result.passedMarkers) {
		const mx = (marker.timestampSeconds / totalT) * cssWidth;
		ctx.beginPath();
		ctx.moveTo(mx, 0);
		ctx.lineTo(mx, cssHeight);
		ctx.stroke();
	}

	ctx.restore();
}
