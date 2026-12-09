import type { PreviewResult, RobotFootprint, TrajectorySample } from '../schema.ts';

/**
 * The swerve overlay: a small square that draws the robot's modules at the timeline cursor the way DogLog
 * Studio's swerve widget does. Commanded states are blue, achieved orange, and the chassis velocity green.
 *
 * Every size below is a fraction of the chassis's longer side, measured from DogLog Studio captures.
 */

export const SWERVE_WIDGET_SIZE_PX = 120;
/** Gap between the overlay and the canvas edge or the HUD next to it. */
export const SWERVE_WIDGET_MARGIN_PX = 10;

export type SwerveWidgetCorner = 'top-left' | 'top-right' | 'bottom-left' | 'bottom-right';

export const SWERVE_COLORS = {
	background: '#2e2423',
	chassis: '#433a39',
	wheelFill: '#221a19',
	wheelStroke: '#a79b9a',
	label: '#a79b9a',
	commanded: '#0171e3',
	achieved: '#eb6e00',
	achievedWheelFill: 'rgba(235, 110, 0, 0.3)',
	achievedWheelStroke: 'rgba(235, 110, 0, 0.8)',
	velocity: '#0b991f',
} as const;

/** Chassis side as a share of the overlay, leaving room for arrows and labels. */
const CHASSIS_SHARE = 0.4;
const CHASSIS_STROKE = 0.022;
const CHASSIS_RADIUS = 0.035;
const WHEEL_LENGTH = 0.205;
const WHEEL_WIDTH = 0.09;
const WHEEL_STROKE = 0.0115;
const WHEEL_RADIUS = 0.025;
const ARROW_WIDTH = 0.022;
const ARROW_HEAD_LENGTH = 0.076;
const ARROW_HEAD_WIDTH = 0.088;
/** An arrow's length is `ARROW_BASE + ARROW_SCALE * speed / maxSpeed`; a zero speed draws none. */
const ARROW_BASE = 0.192;
const ARROW_SCALE = 0.345;
const SPIN_RADIUS = 0.2;
/** The spin arc starts at the robot's front and runs this far, then its head, the way the robot turns. */
const SPIN_SWEEP_RADIANS = (250 * Math.PI) / 180;
const LABEL_OFFSET = 0.075;
const LABEL_FONT = 0.083;
const LABEL_MIN_FONT_PX = 8;
const MIN_SPEED = 1e-3;
const MIN_SPIN = 1e-3;
const LABELS = ['FL', 'FR', 'BL', 'BR'] as const;

/**
 * The speed that draws the longest arrow: the fastest module or chassis speed in the run, so arrows keep
 * their scale while the cursor moves. DogLog scales to the fastest one it draws; with one run both agree at
 * the fastest moment.
 */
export function swerveSpeedScale(result: PreviewResult | null): number {
	let max = 0;
	for (const s of result?.trajectory ?? []) {
		max = Math.max(max, Math.hypot(s.vxMetersPerSec, s.vyMetersPerSec));
		for (const modules of [s.commandedModules, s.achievedModules]) {
			for (let i = 1; i < (modules?.length ?? 0); i += 2) max = Math.max(max, Math.abs(modules[i]));
		}
	}
	return max;
}

export interface SwerveWidgetFrame {
	sample: TrajectorySample;
	footprint: RobotFootprint;
	/** The speed that draws the longest arrow, from `swerveSpeedScale`. */
	maxSpeed: number;
	/** Clockwise turn of the field drawing, so the overlay's robot points the way the field's does. */
	viewRotationRadians?: number;
}

/**
 * Draws the overlay into the `size` square at `(x, y)`, in the current units of `ctx`. The robot points the way
 * it is drawn on the field: its front is `headingRadians` counterclockwise from the canvas's right.
 */
export function drawSwerveWidget(
	ctx: CanvasRenderingContext2D,
	x: number,
	y: number,
	size: number,
	frame: SwerveWidgetFrame,
): void {
	const { sample, footprint, maxSpeed } = frame;
	const length = footprint.bumperLengthMeters;
	const width = footprint.bumperWidthMeters;
	const side = Math.max(length, width, 1e-3);
	const S = size * CHASSIS_SHARE;
	const k = S / side;
	const heading = sample.headingRadians - (frame.viewRotationRadians ?? 0);
	const cx = x + size / 2;
	const cy = y + size / 2;
	// Screen point of a robot-relative point, forward and left of center, in meters.
	const toScreen = (fx: number, fy: number) => {
		const c = Math.cos(heading);
		const s = Math.sin(heading);
		return { x: cx + (fx * c - fy * s) * k, y: cy - (fx * s + fy * c) * k };
	};
	// Screen direction (y down) of a robot-relative angle.
	const screenAngle = (robotAngle: number) => -(heading + robotAngle);
	const arrowLength = (speed: number) =>
		S * (ARROW_BASE + ARROW_SCALE * Math.min(1, Math.abs(speed) / Math.max(maxSpeed, MIN_SPEED)));

	ctx.save();
	ctx.beginPath();
	ctx.rect(x, y, size, size);
	ctx.clip();
	roundRect(ctx, x, y, size, size, Math.min(8, size * 0.07));
	ctx.fillStyle = withAlpha(SWERVE_COLORS.background, 0.9);
	ctx.fill();
	ctx.lineCap = 'round';
	ctx.lineJoin = 'round';

	// Chassis
	ctx.save();
	ctx.translate(cx, cy);
	ctx.rotate(-heading);
	roundRect(ctx, (-length / 2) * k, (-width / 2) * k, length * k, width * k, S * CHASSIS_RADIUS);
	ctx.strokeStyle = SWERVE_COLORS.chassis;
	ctx.lineWidth = S * CHASSIS_STROKE;
	ctx.stroke();
	ctx.restore();

	// Corner labels stay upright
	const fontPx = Math.max(LABEL_MIN_FONT_PX, S * LABEL_FONT);
	ctx.font = `400 ${fontPx}px -apple-system, BlinkMacSystemFont, "Segoe UI", system-ui, sans-serif`;
	ctx.fillStyle = SWERVE_COLORS.label;
	ctx.textAlign = 'center';
	ctx.textBaseline = 'middle';
	const pad = (S * LABEL_OFFSET + fontPx * 0.35) / k;
	const corners: [number, number][] = [
		[length / 2 + pad, width / 2 + pad],
		[length / 2 + pad, -width / 2 - pad],
		[-length / 2 - pad, width / 2 + pad],
		[-length / 2 - pad, -width / 2 - pad],
	];
	corners.forEach(([fx, fy], i) => {
		const p = toScreen(fx, fy);
		ctx.fillText(LABELS[i], p.x, p.y);
	});

	// Chassis velocity and spin, under the modules
	const robotVx =
		sample.vxMetersPerSec * Math.cos(sample.headingRadians) + sample.vyMetersPerSec * Math.sin(sample.headingRadians);
	const robotVy =
		-sample.vxMetersPerSec * Math.sin(sample.headingRadians) + sample.vyMetersPerSec * Math.cos(sample.headingRadians);
	const chassisSpeed = Math.hypot(robotVx, robotVy);
	if (Math.abs(sample.omegaRadiansPerSec) > MIN_SPIN) {
		drawSpin(ctx, cx, cy, S, -heading, Math.sign(sample.omegaRadiansPerSec));
	}
	if (chassisSpeed > MIN_SPEED) {
		drawArrow(
			ctx,
			cx,
			cy,
			screenAngle(Math.atan2(robotVy, robotVx)),
			arrowLength(chassisSpeed),
			S,
			SWERVE_COLORS.velocity,
		);
	}

	// Modules: achieved under commanded
	const positions = footprint.modulePositionsMeters ?? defaultModulePositions(footprint);
	const layers: [number[] | undefined, string, string, string][] = [
		[
			sample.achievedModules,
			SWERVE_COLORS.achievedWheelFill,
			SWERVE_COLORS.achievedWheelStroke,
			SWERVE_COLORS.achieved,
		],
		[sample.commandedModules, SWERVE_COLORS.wheelFill, SWERVE_COLORS.wheelStroke, SWERVE_COLORS.commanded],
	];
	for (const [modules, fill, stroke, arrowColor] of layers) {
		positions.forEach(([fx, fy], i) => {
			const angle = modules?.[2 * i];
			const speed = modules?.[2 * i + 1];
			if (angle === undefined || speed === undefined) return;
			const p = toScreen(fx, fy);
			drawWheel(ctx, p.x, p.y, screenAngle(angle), S, fill, stroke);
			if (Math.abs(speed) > MIN_SPEED) {
				const direction = screenAngle(speed < 0 ? angle + Math.PI : angle);
				drawArrow(ctx, p.x, p.y, direction, arrowLength(speed), S, arrowColor);
			}
		});
	}
	ctx.restore();
}

/** Module positions from the Java wheel base and track width, for results without them. */
function defaultModulePositions(footprint: RobotFootprint): [number, number][] {
	const x = footprint.wheelBaseMeters / 2;
	const y = footprint.trackWidthMeters / 2;
	return [
		[x, y],
		[x, -y],
		[-x, y],
		[-x, -y],
	];
}

function drawWheel(
	ctx: CanvasRenderingContext2D,
	x: number,
	y: number,
	direction: number,
	S: number,
	fill: string,
	stroke: string,
): void {
	ctx.save();
	ctx.translate(x, y);
	ctx.rotate(direction);
	const l = S * WHEEL_LENGTH;
	const w = S * WHEEL_WIDTH;
	roundRect(ctx, -l / 2, -w / 2, l, w, S * WHEEL_RADIUS);
	ctx.fillStyle = fill;
	ctx.fill();
	ctx.strokeStyle = stroke;
	ctx.lineWidth = S * WHEEL_STROKE;
	ctx.stroke();
	ctx.restore();
}

/** An arrow from `(x, y)` along the screen `direction` (radians, y down), `length` long to its tip. */
function drawArrow(
	ctx: CanvasRenderingContext2D,
	x: number,
	y: number,
	direction: number,
	length: number,
	S: number,
	color: string,
): void {
	const head = S * ARROW_HEAD_LENGTH;
	ctx.save();
	ctx.translate(x, y);
	ctx.rotate(direction);
	ctx.strokeStyle = color;
	ctx.fillStyle = color;
	ctx.lineWidth = S * ARROW_WIDTH;
	ctx.lineCap = 'butt';
	ctx.beginPath();
	ctx.moveTo(0, 0);
	ctx.lineTo(Math.max(0, length - head * 0.9), 0);
	ctx.stroke();
	arrowHead(ctx, length, 0, S);
	ctx.restore();
}

/** A filled head with its tip at `(tipX, tipY)`, pointing along +x of the current transform. */
function arrowHead(ctx: CanvasRenderingContext2D, tipX: number, tipY: number, S: number): void {
	const head = S * ARROW_HEAD_LENGTH;
	const half = (S * ARROW_HEAD_WIDTH) / 2;
	ctx.beginPath();
	ctx.moveTo(tipX, tipY);
	ctx.lineTo(tipX - head, tipY - half);
	ctx.lineTo(tipX - head, tipY + half);
	ctx.closePath();
	ctx.fill();
}

/**
 * The spin arc: from the robot's front around the center, counterclockwise on screen for a positive spin, with a
 * head at its end. `front` is the screen direction of the robot's front (y down).
 */
function drawSpin(ctx: CanvasRenderingContext2D, cx: number, cy: number, S: number, front: number, sign: number): void {
	const r = S * SPIN_RADIUS;
	// On screen (y down) counterclockwise is decreasing angle.
	const end = front - sign * SPIN_SWEEP_RADIANS;
	ctx.save();
	ctx.strokeStyle = SWERVE_COLORS.velocity;
	ctx.fillStyle = SWERVE_COLORS.velocity;
	ctx.lineWidth = S * ARROW_WIDTH;
	ctx.lineCap = 'round';
	ctx.beginPath();
	ctx.arc(cx, cy, r, front, end, sign > 0);
	ctx.stroke();
	// Head along the tangent at the end of the arc, its base on the arc
	const headTurn = (S * ARROW_HEAD_LENGTH) / r;
	const tipAngle = end - sign * headTurn;
	ctx.translate(cx + r * Math.cos(tipAngle), cy + r * Math.sin(tipAngle));
	ctx.rotate(tipAngle - (sign * Math.PI) / 2 + (sign * headTurn) / 2);
	arrowHead(ctx, 0, 0, S);
	ctx.restore();
}

function roundRect(ctx: CanvasRenderingContext2D, x: number, y: number, w: number, h: number, r: number): void {
	const radius = Math.max(0, Math.min(r, w / 2, h / 2));
	ctx.beginPath();
	ctx.moveTo(x + radius, y);
	ctx.lineTo(x + w - radius, y);
	ctx.arcTo(x + w, y, x + w, y + radius, radius);
	ctx.lineTo(x + w, y + h - radius);
	ctx.arcTo(x + w, y + h, x + w - radius, y + h, radius);
	ctx.lineTo(x + radius, y + h);
	ctx.arcTo(x, y + h, x, y + h - radius, radius);
	ctx.lineTo(x, y + radius);
	ctx.arcTo(x, y, x + radius, y, radius);
	ctx.closePath();
}

function withAlpha(hex: string, alpha: number): string {
	const n = Number.parseInt(hex.slice(1), 16);
	return `rgba(${(n >> 16) & 255}, ${(n >> 8) & 255}, ${n & 255}, ${alpha})`;
}

export interface SwerveWidgetSlot {
	corner: SwerveWidgetCorner;
	x: number;
	y: number;
}

/**
 * The slot that covers the fewest of `points` (screen points of the drawn path and robot over the run). Ties go to
 * the earlier slot, so callers list their preferred corners first.
 */
export function pickSwerveWidgetSlot(
	slots: readonly SwerveWidgetSlot[],
	points: readonly { x: number; y: number }[],
	size: number,
): SwerveWidgetSlot | null {
	let best: SwerveWidgetSlot | null = null;
	let bestCount = Number.POSITIVE_INFINITY;
	for (const slot of slots) {
		let count = 0;
		for (const p of points) {
			if (p.x >= slot.x && p.x <= slot.x + size && p.y >= slot.y && p.y <= slot.y + size) count++;
		}
		if (count < bestCount) {
			best = slot;
			bestCount = count;
		}
	}
	return best;
}

/**
 * Screen points covering the drawn path and the robot's footprint at each sample. `toScreen` maps field meters to
 * canvas pixels, including any view rotation.
 */
export function swerveWidgetAvoidPoints(
	result: PreviewResult,
	toScreen: (x: number, y: number) => { x: number; y: number },
): { x: number; y: number }[] {
	const points: { x: number; y: number }[] = [];
	const footprint = result.robotFootprint;
	const hl = footprint.halfLengthMeters;
	const hw = footprint.halfWidthMeters;
	const trajectory = result.trajectory;
	const stride = Math.max(1, Math.floor(trajectory.length / 400));
	for (let i = 0; i < trajectory.length; i += stride) {
		const s = trajectory[i];
		const c = Math.cos(s.headingRadians);
		const sn = Math.sin(s.headingRadians);
		points.push(toScreen(s.x, s.y));
		for (const [fx, fy] of [
			[hl, hw],
			[hl, -hw],
			[-hl, hw],
			[-hl, -hw],
		]) {
			points.push(toScreen(s.x + fx * c - fy * sn, s.y + fx * sn + fy * c));
		}
	}
	return points;
}
