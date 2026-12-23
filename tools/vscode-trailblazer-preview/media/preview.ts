import {
	DEFAULT_ALIGN_OPTIONS,
	FIELD_2026_CONFIG,
	type AlignOptions,
	type AutofixCandidate,
	type CameraViewport,
	type ClipEntry,
	type DiagnosticEntry,
	type DisturbanceEvent,
	type DisturbanceKind,
	type ModuleStartOptions,
	type PreviewResult,
	type RobotModel,
	type SegmentDescriptor,
	type TrajectorySample,
	type WaypointEntry,
	FULL_FIELD_VIEWPORT,
	applyRobotModel,
	boundsToViewport,
	computeAutoCropBounds,
	computeClipViewport,
	computeWaypointViewport,
	heatmapColor,
	interpolateViewport,
	panViewport,
	parsePreviewResult,
	sampleTrajectoryAtTime,
	visibleFieldFraction,
	wheelZoomFactor,
	zoomViewportAtCursor,
} from '../schema.ts';
import {
	WHEEL_STARTS,
	type MotionError,
	motionAtDistance,
	motionAtTime,
	motionError,
	motionRows,
	normalizeModuleStart,
} from '../motion.ts';
import {
	SWERVE_WIDGET_MARGIN_PX,
	SWERVE_WIDGET_SIZE_PX,
	type SwerveWidgetSlot,
	drawSwerveWidget,
	pickSwerveWidgetSlot,
	swerveSpeedScale,
	swerveWidgetAvoidPoints,
} from './swerve-widget.ts';
import {
	ALIGN_STATE_COLORS,
	CAMERA_TRANSITION_MS,
	EDIT_ZOOM_HOLD_MS,
	PATH_REVEAL_MS,
	type MotionLayers,
	type PickPreviewState,
	type ScreenTransform,
	fieldToApproach,
	findNearestTrajectorySample,
	hitTestAlignInstance,
	hitTestAlignPress,
	hitTestAlignVelocity,
	alignVelocityFromPoint,
	hitTestClip,
	hitTestDisturbanceGizmo,
	hitTestWaypoint,
	renderFieldCanvas,
	renderTimelineCanvas,
} from './renderer.ts';
import { buildSuggestedVideoFilename, exportPathVideo } from './video-export.ts';

export const PLAYBACK_SPEEDS = [0.25, 0.5, 1, 2, 4, 8] as const;

/** Diagnostic codes that point at a clip: the planned path's, and the simulated robot's. */
const CLIP_DIAGNOSTIC_CODES = new Set(['PATH_CLIP', 'KEEPOUT_VIOLATION']);

/** The clip a PATH_CLIP or KEEPOUT_VIOLATION diagnostic is about, or null. */
export function findClipForDiagnostic(result: PreviewResult | null, diag: DiagnosticEntry): ClipEntry | null {
	if (!result || !CLIP_DIAGNOSTIC_CODES.has(diag.code)) return null;
	const kind = diag.code === 'PATH_CLIP' ? 'PLANNED' : 'SIMULATED';
	const inSegment = result.clips.filter((c) => c.segmentId === diag.segmentId);
	// A simulated hit on a planned clip is folded into the planned clip, so its alert opens that one
	const ofKind = inSegment.filter((c) => c.kind === kind);
	const matches = ofKind.length > 0 ? ofKind : inSegment.filter((c) => c.kind === 'PLANNED');
	if (matches.length === 0) return null;
	const t = diag.timestampSeconds;
	if (t === null) return matches[0];
	return matches.reduce((best, c) =>
		Math.abs((c.timeSeconds ?? 0) - t) < Math.abs((best.timeSeconds ?? 0) - t) ? c : best,
	);
}

/** The same clip in a newer result: same kind, segment and obstacle, nearest first contact. */
export function findMatchingClip(result: PreviewResult | null, clip: ClipEntry): ClipEntry | null {
	const matches = (result?.clips ?? []).filter(
		(c) => c.kind === clip.kind && c.segmentId === clip.segmentId && c.obstacleId === clip.obstacleId,
	);
	if (matches.length === 0) return null;
	const d = (c: ClipEntry) =>
		Math.hypot(c.firstContact.x - clip.firstContact.x, c.firstContact.y - clip.firstContact.y);
	return matches.reduce((best, c) => (d(c) < d(best) ? c : best));
}

/** "+0.06 s", "−0.12 s", "±0.00 s" */
export function formatDeltaSeconds(delta: number): string {
	if (Math.abs(delta) < 0.005) return '±0.00 s';
	return `${delta > 0 ? '+' : '−'}${Math.abs(delta).toFixed(2)} s`;
}

/** One line about a clip: how deep, when, and where in the source. */
export function describeClip(clip: ClipEntry): string {
	const parts = [`${Math.round(clip.depthMeters * 100)} cm deep`];
	if (clip.timeSeconds !== null) parts.push(`${clip.timeSeconds.toFixed(2)} s`);
	if (clip.line !== null) parts.push(`line ${clip.line}`);
	if (clip.kind === 'SIMULATED') parts.push(clip.withDisturbances ? 'simulated, with disturbances' : 'simulated robot');
	return parts.join(' · ');
}

/** How long (ms) the zoom box stays after zooming or panning stops (Studio's `activeMs`) */
const ZOOM_ACTIVE_MS = 800;
/** Pointer travel (px) that makes a press on the field a pan instead of a click */
const PAN_SLOP_PX = 3;

let disturbanceIdSeq = 1;

/** Where and how the driver presses align: start in the approach frame (meters), speed (m/s), angles (degrees). */
export const ALIGN_PRESS_PRESETS: Record<string, Partial<AlignOptions>> = {
	Parked: { startXMeters: -1.8, startYMeters: 0.7, speedMetersPerSec: 0, speedAngleDegrees: 0, startHeadingDegrees: 0 },
	Cruise: {
		startXMeters: -2.6,
		startYMeters: 1.0,
		speedMetersPerSec: 2.5,
		speedAngleDegrees: 11,
		startHeadingDegrees: 0,
	},
	Sprint: {
		startXMeters: -2.1,
		startYMeters: 2.3,
		speedMetersPerSec: 4.2,
		speedAngleDegrees: 3,
		startHeadingDegrees: 0,
	},
	Strafe: {
		startXMeters: -1.9,
		startYMeters: 2.4,
		speedMetersPerSec: 3.0,
		speedAngleDegrees: 77,
		startHeadingDegrees: 0,
	},
	Behind: {
		startXMeters: 2.6,
		startYMeters: 2.2,
		speedMetersPerSec: 1.5,
		speedAngleDegrees: 34,
		startHeadingDegrees: 137,
	},
};

/** Whether `options` already matches every value in `preset` */
export function matchesAlignPreset(options: AlignOptions, preset: Partial<AlignOptions>): boolean {
	return Object.entries(preset).every(([key, value]) => options[key as keyof AlignOptions] === value);
}

export function createDefaultDisturbance(kind: DisturbanceKind, timestampSeconds: number): DisturbanceEvent {
	const t = Math.max(0, Math.round(timestampSeconds * 100) / 100);
	const id = `dist-${disturbanceIdSeq++}-${Date.now().toString(36).slice(-4)}`;
	if (kind === 'VISION_JUMP') {
		return {
			id,
			enabled: true,
			kind: 'VISION_JUMP',
			frame: 'FIELD',
			timestampSeconds: t,
			durationSeconds: 0,
			dxMeters: 0.45,
			dyMeters: -0.35,
			dThetaDegrees: 18,
			dvxMetersPerSec: 0,
			dvyMetersPerSec: 0,
			dOmegaDegreesPerSec: 0,
			triggerRelatch: false,
		};
	}
	if (kind === 'START_OFFSET') {
		return {
			id,
			enabled: true,
			kind: 'START_OFFSET',
			frame: 'FIELD',
			timestampSeconds: 0,
			durationSeconds: 0,
			dxMeters: -0.25,
			dyMeters: 0.25,
			dThetaDegrees: 15,
			dvxMetersPerSec: 0,
			dvyMetersPerSec: 0,
			dOmegaDegreesPerSec: 0,
			triggerRelatch: false,
		};
	}
	return {
		id,
		enabled: true,
		kind: 'PUSH',
		frame: 'ROBOT',
		timestampSeconds: t,
		durationSeconds: 0.28,
		dxMeters: 0.0,
		dyMeters: 0.65,
		dThetaDegrees: 10,
		dvxMetersPerSec: -0.8,
		dvyMetersPerSec: 2.2,
		dOmegaDegreesPerSec: 45,
		triggerRelatch: false,
	};
}

/** Colour each disturbance kind is drawn in, on the field, the timeline and the sidebar */
export function disturbanceColor(kind: DisturbanceKind): string {
	return kind === 'PUSH' ? '#f59e0b' : kind === 'VISION_JUMP' ? '#38bdf8' : '#e879f9';
}

export function disturbanceKindName(kind: DisturbanceKind): string {
	return kind === 'VISION_JUMP' ? 'Vision jump' : kind === 'START_OFFSET' ? 'Start offset' : 'Push';
}

/** A push's velocity kick follows its displacement, so dragging the arrow is the only thing to set */
export function syncPushKick(ev: DisturbanceEvent): void {
	if (ev.kind !== 'PUSH') return;
	ev.dvxMetersPerSec = Math.round(ev.dxMeters * 2.5 * 100) / 100;
	ev.dvyMetersPerSec = Math.round(ev.dyMeters * 2.5 * 100) / 100;
}

/** Switches a disturbance between a push and a vision jump, keeping where and when it happens */
export function setDisturbanceKind(ev: DisturbanceEvent, kind: 'PUSH' | 'VISION_JUMP'): void {
	if (ev.kind === kind || ev.kind === 'START_OFFSET') return;
	ev.kind = kind;
	if (kind === 'VISION_JUMP') {
		ev.durationSeconds = 0;
		ev.dvxMetersPerSec = 0;
		ev.dvyMetersPerSec = 0;
		ev.dOmegaDegreesPerSec = 0;
	} else {
		ev.durationSeconds = 0.28;
		ev.dOmegaDegreesPerSec = 45;
		syncPushKick(ev);
	}
}

export function formatDisturbanceSummary(ev: DisturbanceEvent): string {
	const disp = Math.hypot(ev.dxMeters, ev.dyMeters);
	const vel = Math.hypot(ev.dvxMetersPerSec, ev.dvyMetersPerSec);
	if (ev.kind === 'START_OFFSET') {
		return `0.00s · ${disp.toFixed(2)}m, ${ev.dThetaDegrees.toFixed(0)}°`;
	}
	if (ev.kind === 'VISION_JUMP') {
		return `${ev.timestampSeconds.toFixed(2)}s · ${disp.toFixed(2)}m, ${ev.dThetaDegrees.toFixed(0)}°`;
	}
	return `${ev.timestampSeconds.toFixed(2)}s (${ev.durationSeconds.toFixed(2)}s) · ${disp.toFixed(2)}m, ${vel.toFixed(1)}m/s`;
}

export function formatDisturbanceJunitSnippet(
	autoClass: string,
	segmentId: string,
	events: readonly DisturbanceEvent[],
): string {
	const enabled = events.filter((e) => e.enabled);
	const payload = JSON.stringify(enabled, null, 2);
	const lines = [
		`// Trailblazer 3 disturbance scenario for ${autoClass} (${segmentId})`,
		`// JSON events:`,
		...payload.split('\n').map((l) => `// ${l}`),
		`// Apply in simulation loop:`,
	];
	for (const ev of enabled) {
		if (ev.kind === 'START_OFFSET') {
			lines.push(
				`// START_OFFSET (${ev.frame}): dx=${ev.dxMeters}m, dy=${ev.dyMeters}m, dTheta=${ev.dThetaDegrees}deg, dv=(${ev.dvxMetersPerSec}, ${ev.dvyMetersPerSec}, ${ev.dOmegaDegreesPerSec}deg/s)`,
			);
		} else if (ev.kind === 'VISION_JUMP') {
			lines.push(
				`if (Math.abs(sim.time - ${ev.timestampSeconds.toFixed(2)}) < sim.dt * 0.5) { /* VISION_JUMP (${ev.frame}): dx=${ev.dxMeters}, dy=${ev.dyMeters}, dTheta=${ev.dThetaDegrees}deg */ }`,
			);
		} else {
			lines.push(
				`if (sim.time >= ${ev.timestampSeconds.toFixed(2)} && sim.time < ${(ev.timestampSeconds + ev.durationSeconds).toFixed(2)}) { /* PUSH (${ev.frame}): total dx=${ev.dxMeters}m, dy=${ev.dyMeters}m, dTheta=${ev.dThetaDegrees}deg, dv=(${ev.dvxMetersPerSec}, ${ev.dvyMetersPerSec}) m/s */ }`,
			);
		}
	}
	return lines.join('\n');
}

export function formatTimelineTime(seconds: number): string {
	if (!Number.isFinite(seconds) || seconds < 0) return '0:00.00';
	const hundredths = Math.round(seconds * 100);
	const minutes = Math.floor(hundredths / 6000);
	const secs = ((hundredths % 6000) / 100).toFixed(2).padStart(5, '0');
	return `${minutes}:${secs}`;
}

/** Parses `m:ss.cc` or raw seconds into seconds, or `undefined` if invalid. */
export function parseTimelineTime(text: string): number | undefined {
	const match = /^(?:(\d+):)?(\d+(?:\.\d*)?|\.\d+)$/u.exec(text.trim());
	if (!match) return undefined;
	const [, minutes = '0', seconds = '0'] = match;
	const parsed = Number(minutes) * 60 + Number(seconds);
	return Number.isFinite(parsed) ? parsed : undefined;
}

export class TimelineController {
	public totalDurationSeconds = 0;
	public hoveredTimeSeconds: number | null = null;
	public pinnedTimeSeconds: number | null = null;
	private speed = 1;
	private playing = false;
	private lastPlayTickMs = 0;

	public setTotalDuration(durationSeconds: number): void {
		this.totalDurationSeconds = Math.max(0, Number.isFinite(durationSeconds) ? durationSeconds : 0);
		if (this.pinnedTimeSeconds !== null && this.pinnedTimeSeconds > this.totalDurationSeconds) {
			this.pinnedTimeSeconds = this.totalDurationSeconds;
		}
		if (this.hoveredTimeSeconds !== null && this.hoveredTimeSeconds > this.totalDurationSeconds) {
			this.hoveredTimeSeconds = this.totalDurationSeconds;
		}
	}

	public setSpeed(nextSpeed: number): void {
		if (PLAYBACK_SPEEDS.includes(nextSpeed as (typeof PLAYBACK_SPEEDS)[number])) {
			this.speed = nextSpeed;
		}
	}

	public getSpeed(): number {
		return this.speed;
	}

	public changeSpeed(direction: 1 | -1): number {
		const idx = PLAYBACK_SPEEDS.indexOf(this.speed as (typeof PLAYBACK_SPEEDS)[number]);
		const next = PLAYBACK_SPEEDS[idx + direction];
		if (next !== undefined) {
			this.speed = next;
		}
		return this.speed;
	}

	public hoverAtTime(timeSeconds: number): number {
		const clamped = this.clampTime(timeSeconds);
		this.hoveredTimeSeconds = clamped;
		return this.activeTimeSeconds();
	}

	public hoverAtFraction(fraction: number): number {
		return this.hoverAtTime(fraction * this.totalDurationSeconds);
	}

	public clearHover(): void {
		this.hoveredTimeSeconds = null;
	}

	public seekToTime(timeSeconds: number, nowMs?: number): number {
		this.pinnedTimeSeconds = this.clampTime(timeSeconds);
		if (this.playing && nowMs !== undefined) {
			this.lastPlayTickMs = nowMs;
		}
		return this.pinnedTimeSeconds;
	}

	public seekToFraction(fraction: number, nowMs?: number): number {
		return this.seekToTime(fraction * this.totalDurationSeconds, nowMs);
	}

	public seekByFractionDelta(fractionDelta: number, nowMs?: number): number {
		const base = this.playheadTimeSeconds();
		return this.seekToTime(base + fractionDelta * this.totalDurationSeconds, nowMs);
	}

	public clickAtTime(timeSeconds: number): number | null {
		this.playing = false;
		const clamped = this.clampTime(timeSeconds);
		if (
			this.pinnedTimeSeconds !== null &&
			Math.abs(this.pinnedTimeSeconds - clamped) <= Math.max(0.03, this.totalDurationSeconds * 0.015)
		) {
			this.pinnedTimeSeconds = null;
		} else {
			this.pinnedTimeSeconds = clamped;
		}
		return this.pinnedTimeSeconds;
	}

	public clickAtFraction(fraction: number): number | null {
		return this.clickAtTime(fraction * this.totalDurationSeconds);
	}

	public unpin(): void {
		this.playing = false;
		this.pinnedTimeSeconds = null;
	}

	public isPinned(): boolean {
		return this.pinnedTimeSeconds !== null;
	}

	public isPlaying(): boolean {
		return this.playing;
	}

	/** Toggles playback at the configured speed, restarting from 0.00 s if currently at the end. */
	public togglePlay(nowMs: number): boolean {
		if (this.playing) {
			this.playing = false;
			return false;
		}
		if (this.totalDurationSeconds <= 0) return false;
		const startFrom =
			this.pinnedTimeSeconds !== null && this.pinnedTimeSeconds < this.totalDurationSeconds - 1e-3
				? this.pinnedTimeSeconds
				: 0;
		this.pinnedTimeSeconds = startFrom;
		this.lastPlayTickMs = nowMs;
		this.playing = true;
		return true;
	}

	/** Steps playback forward by `(nowMs - lastPlayTickMs) / 1000 * speed`. */
	public stepPlayback(nowMs: number): number {
		if (!this.playing) return this.activeTimeSeconds();
		const dtSec = Math.max(0, (nowMs - this.lastPlayTickMs) / 1000) * this.speed;
		this.lastPlayTickMs = nowMs;
		const nextT = (this.pinnedTimeSeconds ?? 0) + dtSec;
		if (nextT >= this.totalDurationSeconds) {
			this.pinnedTimeSeconds = this.totalDurationSeconds;
			this.playing = false;
		} else {
			this.pinnedTimeSeconds = nextT;
		}
		return this.activeTimeSeconds();
	}

	public activeTimeSeconds(): number {
		return this.pinnedTimeSeconds ?? this.hoveredTimeSeconds ?? this.totalDurationSeconds;
	}

	public playheadTimeSeconds(): number {
		return this.pinnedTimeSeconds ?? this.totalDurationSeconds;
	}

	private clampTime(t: number): number {
		if (!Number.isFinite(t)) return 0;
		return Math.max(0, Math.min(this.totalDurationSeconds, t));
	}
}

export class CameraAnimator {
	private current: CameraViewport;
	private startViewport: CameraViewport;
	private targetViewport: CameraViewport;
	private transitionStartMs = 0;
	private transitioning = false;

	public constructor(initial?: CameraViewport) {
		const fallback: CameraViewport = initial ?? {
			centerX: FIELD_2026_CONFIG.fieldLengthMeters * 0.5,
			centerY: FIELD_2026_CONFIG.fieldWidthMeters * 0.5,
			spanX: FIELD_2026_CONFIG.fieldLengthMeters + 2.0,
			spanY: FIELD_2026_CONFIG.fieldWidthMeters + 2.0,
		};
		this.current = { ...fallback };
		this.startViewport = { ...fallback };
		this.targetViewport = { ...fallback };
	}

	public snapTo(viewport: CameraViewport): void {
		this.current = { ...viewport };
		this.startViewport = { ...viewport };
		this.targetViewport = { ...viewport };
		this.transitioning = false;
	}

	public animateTo(viewport: CameraViewport, nowMs: number): void {
		const cur = this.sample(nowMs);
		this.startViewport = { ...cur };
		this.targetViewport = { ...viewport };
		this.transitionStartMs = nowMs;
		this.transitioning = true;
	}

	public zoomAtCursor(
		widthCssPx: number,
		heightCssPx: number,
		cursorCssX: number,
		cursorCssY: number,
		zoomFactor: number,
		nowMs: number,
	): CameraViewport {
		const cur = this.sample(nowMs);
		const zoomed = zoomViewportAtCursor(cur, widthCssPx, heightCssPx, cursorCssX, cursorCssY, zoomFactor);
		this.snapTo(zoomed);
		return zoomed;
	}

	/** Moves the camera by a field-meter offset right away, cancelling any transition, like `zoomAtCursor` */
	public panBy(dxMeters: number, dyMeters: number, nowMs: number): CameraViewport {
		const panned = panViewport(this.sample(nowMs), dxMeters, dyMeters);
		this.snapTo(panned);
		return panned;
	}

	public sample(nowMs: number): CameraViewport {
		if (!this.transitioning) return this.current;
		const elapsed = Math.max(0, nowMs - this.transitionStartMs);
		if (elapsed >= CAMERA_TRANSITION_MS) {
			this.current = { ...this.targetViewport };
			this.transitioning = false;
			return this.current;
		}
		this.current = interpolateViewport(this.startViewport, this.targetViewport, elapsed / CAMERA_TRANSITION_MS);
		return this.current;
	}

	public isTransitioning(): boolean {
		return this.transitioning;
	}

	public getTargetViewport(): CameraViewport {
		return this.transitioning ? this.targetViewport : this.current;
	}
}

/** Resolves a unique source match in the active segment or across the whole auto. */
export function findWaypointForSourceLine(
	waypoints: readonly WaypointEntry[],
	line: number,
	segmentId?: string | null,
): WaypointEntry | null {
	let match: WaypointEntry | null = null;
	for (const waypoint of waypoints) {
		if (segmentId && waypoint.segmentId !== segmentId) continue;
		const start = waypoint.sourceLine;
		if (start === null || line < start || line > (waypoint.sourceEndLine ?? start)) continue;
		if (match) return null;
		match = waypoint;
	}
	return match;
}

interface SavedWebviewState {
	pinnedWholeAuto?: boolean;
	diffMode?: boolean;
	alliance?: 'Blue' | 'Red';
	robotConfigId?: '581' | '9991' | '9981';
	playbackSpeed?: number;
	videoTelemetry?: boolean;
	alignView?: 'target' | 'field';
	motionLayers?: Partial<MotionLayers>;
}

declare function acquireVsCodeApi(): {
	getState: () => SavedWebviewState | undefined;
	setState: (state: SavedWebviewState) => void;
	postMessage: (message: Record<string, unknown>) => void;
};

function bootWebview() {
	if (typeof document === 'undefined' || typeof window === 'undefined') return;
	const fieldCanvas = document.querySelector<HTMLCanvasElement>('#field-canvas');
	const timelineCanvas = document.querySelector<HTMLCanvasElement>('#timeline-canvas');
	if (!fieldCanvas || !timelineCanvas) return;

	const vscode = typeof acquireVsCodeApi === 'function' ? acquireVsCodeApi() : null;
	const saved = vscode?.getState();

	let currentResult: PreviewResult | null = null;
	let baselineResult: PreviewResult | null = null;
	let segments: SegmentDescriptor[] = [];
	let diagnostics: DiagnosticEntry[] = [];
	/** The worker's diagnostics, before the DogLog robot notes are added. */
	let workerDiagnostics: DiagnosticEntry[] = [];
	/** The robot as DogLog Studio's config draws it, or null to draw the Java numbers. */
	let robotModel: RobotModel | null = null;
	let robotDiagnostics: DiagnosticEntry[] = [];
	const drawnCache = new WeakMap<PreviewResult, { model: RobotModel | null; drawn: PreviewResult }>();
	/** `result` with its footprint drawn from DogLog, cached so each frame draws the same object. */
	function drawn(result: PreviewResult): PreviewResult;
	function drawn(result: PreviewResult | null): PreviewResult | null;
	function drawn(result: PreviewResult | null): PreviewResult | null {
		if (!result) return null;
		const hit = drawnCache.get(result);
		if (hit && hit.model === robotModel) return hit.drawn;
		const next = applyRobotModel(result, robotModel);
		drawnCache.set(result, { model: robotModel, drawn: next });
		return next;
	}
	/** Whether the swerve overlay is shown, remembered for the workspace by the extension */
	let swerveWidgetOn = document.body.dataset.swerveWidget !== 'false';
	/** The overlay's corner, picked when the path or the settled camera changes */
	let swerveSlot: SwerveWidgetSlot | null = null;
	let swerveSlotKey = '';
	const swerveScaleCache = new WeakMap<PreviewResult, number>();
	function combineDiagnostics() {
		diagnostics = [...workerDiagnostics, ...robotDiagnostics];
	}
	let stale = false;
	let pinnedWholeAuto = Boolean(saved?.pinnedWholeAuto);
	let diffMode = Boolean(saved?.diffMode);
	let selectedSegmentId: string | null = null;
	let activeWaypointIndex: number | null = null;
	let alliance: 'Blue' | 'Red' = saved?.alliance ?? 'Blue';
	let robotConfigId: '581' | '9991' | '9981' = saved?.robotConfigId ?? '581';
	let videoTelemetry = saved?.videoTelemetry ?? true;
	let exportingVideo = false;
	/** The clip the author clicked: zoomed to, drawn on top, and shown in the clip card */
	let focusedClip: ClipEntry | null = null;
	let hoveredClipId: string | null = null;
	/** Fixes for the focused clip, as the worker last answered */
	let fixState: {
		clipId: string;
		/** Alliance, robot and source revision the fixes were asked for; they're dropped when any changes */
		key: string;
		status: 'loading' | 'done' | 'error';
		candidates: AutofixCandidate[];
		message: string | null;
	} | null = null;
	let previewCandidate: AutofixCandidate | null = null;
	/** The last autofix applied, while it can still be undone from the panel */
	let appliedFix: { title: string } | null = null;

	const timeline = new TimelineController();
	if (typeof saved?.playbackSpeed === 'number') {
		timeline.setSpeed(saved.playbackSpeed);
	}
	const camera = new CameraAnimator();
	let lastTransform: ScreenTransform | null = null;
	let hasInitializedCamera = false;
	let lastScopeKey = '';
	let revealStartMs = 0;
	let revealActive = false;
	let editZoomBackTimer: ReturnType<typeof setTimeout> | null = null;
	let pointFocus: WaypointEntry | null = null;
	let editedWaypointLine: number | null = null;
	let refitWhenRefreshed = false;
	let sourceRevision = 0;
	let resultRevision = -1;
	let rafId = 0;

	const fieldImage = new Image();
	const fieldImageUrl = document.body.dataset.fieldImage;
	if (fieldImageUrl) {
		fieldImage.onload = () => scheduleFrame();
		fieldImage.src = fieldImageUrl;
	}
	const fieldImage2025 = new Image();
	const fieldImage2025Url =
		document.body.dataset.fieldImage_2025 ?? document.body.getAttribute?.('data-field-image-2025');
	if (fieldImage2025Url && !fieldImage2025Url.startsWith('{{')) {
		fieldImage2025.onload = () => scheduleFrame();
		fieldImage2025.src = fieldImage2025Url;
	}
	/** The field image for the result's season */
	const fieldImageFor = (result: PreviewResult | null) => (result?.field === '2025' ? fieldImage2025 : fieldImage);
	/** Auto align is shown in the target's own frame (end heading up) or as the field is */
	let alignView: 'target' | 'field' = saved?.alignView ?? 'target';

	const el = <T extends Element>(sel: string) => document.querySelector<T>(sel)!;
	const canvasStage = el<HTMLElement>('.canvas-stage');
	const minimap = el<HTMLDivElement>('#field-minimap');
	const swerveCanvas = el<HTMLCanvasElement>('#swerve-widget');
	const swerveBtn = el<HTMLButtonElement>('#btn-swerve');
	const minimapCanvas = el<HTMLCanvasElement>('#minimap-canvas');
	const minimapOutline = el<HTMLDivElement>('#minimap-outline');
	const diagStrip = el<HTMLDivElement>('#diagnostics-strip');
	const clipCard = el<HTMLDivElement>('#clip-card');
	const clipTooltip = el<HTMLDivElement>('#clip-tooltip');
	const timelineAlerts = el<HTMLDivElement>('#timeline-alerts');
	const timelineEvents = el<HTMLDivElement>('#timeline-events');
	const segGroup = el<HTMLDivElement>('#segment-pills');
	const segMenu = el<HTMLDivElement>('#segment-menu');
	const segMenuBtn = el<HTMLButtonElement>('#btn-segment-menu');
	const segMenuLabel = el<HTMLSpanElement>('#segment-menu-label');
	const segPopover = el<HTMLDivElement>('#segment-popover');
	const hudTopLeft = el<HTMLElement>('.hud-top-left');
	const hudTopRight = el<HTMLElement>('.hud-top-right');
	const hudBottomLeft = el<HTMLElement>('.hud-bottom-left');
	const modeCursorBtn = el<HTMLButtonElement>('#mode-cursor');
	const modeWholeBtn = el<HTMLButtonElement>('#mode-whole');
	const disturbancesBtn = el<HTMLButtonElement>('#btn-disturbances');
	const disturbanceCountBadge = el<HTMLSpanElement>('#disturbance-count-badge');
	const disturbanceDrawer = el<HTMLElement>('#disturbance-drawer');
	const disturbanceHint = el<HTMLDivElement>('#disturbance-hint');
	const exportDisturbancesBtn = el<HTMLButtonElement>('#btn-export-disturbances');
	const clearDisturbancesBtn = el<HTMLButtonElement>('#btn-clear-disturbances');
	const disturbanceSummary = el<HTMLDivElement>('#disturbance-summary');
	const disturbanceList = el<HTMLDivElement>('#disturbance-list');
	const disturbanceEditor = el<HTMLDivElement>('#disturbance-editor');
	const diffBtn = el<HTMLButtonElement>('#btn-diff');
	const fitBtn = el<HTMLButtonElement>('#btn-fit');
	const exportVideoBtn = el<HTMLButtonElement>('#btn-export-video');
	const playBtn = el<HTMLButtonElement>('#btn-play');
	const iconPlay = el<SVGElement>('#icon-play');
	const iconPause = el<SVGElement>('#icon-pause');
	const speedBtn = el<HTMLButtonElement>('#btn-speed');
	const speedValue = el<HTMLSpanElement>('#speed-value');
	const speedPopover = el<HTMLDivElement>('#speed-popover');
	const cursorTimeWrap = el<HTMLSpanElement>('#cursor-time-wrap');
	const cursorTimeBtn = el<HTMLButtonElement>('#btn-cursor-time');
	const cursorTimeInput = el<HTMLInputElement>('#input-cursor-time');
	const optionsBtn = el<HTMLButtonElement>('#btn-options');
	const optionsPopover = el<HTMLDivElement>('#options-popover');
	const staleBadge = el<HTMLSpanElement>('#stale-badge');
	const diffDeltaBadge = el<HTMLSpanElement>('#diff-delta-badge');
	const slowdownBadge = el<HTMLSpanElement>('#slowdown-badge');
	const speedReadout = el<HTMLSpanElement>('#speed-readout');
	const durationReadout = el<HTMLSpanElement>('#duration-readout');
	const timelineSlider = el<HTMLElement>('#timeline-slider');
	const timelineScrubber = el<HTMLElement>('#timeline-scrubber');
	const timelineHoverLine = el<HTMLDivElement>('#timeline-hover-line');
	const timelinePlayhead = el<HTMLDivElement>('#timeline-playhead');
	const timelineTooltip = el<HTMLDivElement>('#timeline-tooltip');
	const timelineStates = el<HTMLDivElement>('#timeline-states');
	const alignSection = el<HTMLElement>('#align-section');
	const alignTargetLabel = el<HTMLSpanElement>('#align-target');
	const alignSummary = el<HTMLDivElement>('#align-summary');
	const alignPressCard = el<HTMLDivElement>('#align-press');
	const alignTimingCard = el<HTMLDivElement>('#align-timing');
	const motionSection = el<HTMLElement>('#motion-section');
	const motionOptions = el<HTMLDivElement>('#motion-options');
	const motionErrorText = el<HTMLDivElement>('#motion-error');
	const motionTimings = el<HTMLDivElement>('#motion-timings');
	const startOffsetHint = el<HTMLDivElement>('#hint-start-offset');
	const alignViewGroup = el<HTMLDivElement>('#align-view');
	const viewTargetBtn = el<HTMLButtonElement>('#view-target');
	const viewFieldBtn = el<HTMLButtonElement>('#view-field');
	const alignInstances = document.createElement('div');
	alignInstances.className = 'align-instances';
	alignInstances.setAttribute('role', 'group');
	alignInstances.setAttribute('aria-label', 'Placements');

	let motionLayers: MotionLayers = { expected: true, live: false, ...saved?.motionLayers };
	let moduleStart: ModuleStartOptions = normalizeModuleStart(null);
	let motionControls: Array<() => void> = [];

	let alignOptions: AlignOptions = { ...DEFAULT_ALIGN_OPTIONS };
	let alignSendTimer: ReturnType<typeof setTimeout> | null = null;
	/** The align panel is rebuilt only when its shape changes, so a slider being dragged is never replaced */
	let alignPanelWaits: boolean | null = null;
	let alignControls: Array<() => void> = [];
	/** The press robot being dragged, then held where it was dropped until the next result arrives */
	let pressDrag: { pointerId: number; x: number; y: number; moved: boolean } | null = null;
	let pendingPress: { x: number; y: number } | null = null;
	/** The press velocity arrow's tip being dragged; speed and aim update live and are sent on release */
	let velocityDrag: {
		pointerId: number;
		start: { x: number; y: number };
		before: Pick<AlignOptions, 'speedMetersPerSec' | 'speedAngleDegrees'>;
		moved: boolean;
	} | null = null;

	let timelineDiagnostics: DiagnosticEntry[] = [];
	let editingCursorTime = false;
	let cursorTimeEditInitial = '';
	let disturbances: DisturbanceEvent[] = [];
	let baselineKind: 'git' | 'disturbance' | null = null;
	let disturbanceDrawerOpen = false;
	let selectedDisturbanceId: string | null = null;
	let pickPreview: PickPreviewState | null = null;
	let preserveTimelineOnNextResult = false;
	let suppressNextCanvasClick = false;
	/** A press on open field that becomes a pan once it travels past PAN_SLOP_PX */
	let panDrag: { pointerId: number; x: number; y: number; moved: number; active: boolean } | null = null;
	/** Whether the zoom box is up: for ZOOM_ACTIVE_MS after zooming or panning by hand, like Studio */
	let zoomActive = false;
	let zoomActiveTimer: ReturnType<typeof setTimeout> | null = null;
	let disturbanceSendTimer: ReturnType<typeof setTimeout> | null = null;
	let canvasDragState:
		| {
				mode: 'pick';
				kind: DisturbanceKind;
				t: number;
				/** Becomes true once the press travels past PAN_SLOP_PX; a press that doesn't stays a click */
				armed: boolean;
				startClientX: number;
				startClientY: number;
				anchorX: number;
				anchorY: number;
				headingRadians: number;
		  }
		| {
				mode: 'gizmo';
				eventId: string;
				part: 'handle' | 'anchor';
		  }
		| null = null;

	// The disturbance sidebar starts open when the panel has room for it beside the field
	disturbanceDrawerOpen = (window.innerWidth ?? 0) >= 760;
	disturbanceDrawer.hidden = !disturbanceDrawerOpen;
	disturbancesBtn.setAttribute('aria-pressed', String(disturbanceDrawerOpen));
	disturbanceSummary.hidden = true;
	disturbanceEditor.hidden = true;

	function setDisturbanceDrawerOpen(open: boolean) {
		disturbanceDrawerOpen = open;
		disturbanceDrawer.hidden = !open;
		disturbancesBtn.setAttribute('aria-pressed', String(open));
		if (!open) {
			setPickPreview(null);
		} else {
			scheduleFrame();
		}
	}

	function setPickPreview(next: PickPreviewState | null) {
		pickPreview = next;
		if (canvasStage.dataset) canvasStage.dataset.picking = String(next !== null);
		scheduleFrame();
	}

	function removeDisturbance(id: string) {
		disturbances = disturbances.filter((d) => d.id !== id);
		if (selectedDisturbanceId === id) selectedDisturbanceId = null;
		commitDisturbances(true);
	}

	function commitDisturbances(immediate = false) {
		renderDisturbanceSuite();
		renderTimelineEvents();
		scheduleFrame();
		if (disturbanceSendTimer !== null) {
			clearTimeout(disturbanceSendTimer);
			disturbanceSendTimer = null;
		}
		const send = () => {
			preserveTimelineOnNextResult = true;
			vscode?.postMessage({ type: 'setDisturbances', disturbances });
		};
		if (immediate) {
			send();
		} else {
			disturbanceSendTimer = setTimeout(() => {
				disturbanceSendTimer = null;
				send();
			}, 75);
		}
	}

	function makeNumberField(
		labelText: string,
		value: number,
		step: string,
		onChange: (nextVal: number) => void,
	): HTMLLabelElement {
		const field = document.createElement('label');
		field.className = 'editor-field';
		const lbl = document.createElement('span');
		lbl.className = 'editor-field-label';
		lbl.textContent = labelText;
		const inp = document.createElement('input');
		inp.type = 'number';
		inp.className = 'editor-input';
		inp.step = step;
		inp.value = String(Math.round(value * 1000) / 1000);
		inp.addEventListener('change', () => {
			const parsed = Number(inp.value);
			if (Number.isFinite(parsed)) {
				onChange(parsed);
			}
		});
		field.append(lbl, inp);
		return field;
	}

	function makeSummaryChip(
		labelText: string,
		valueText: string,
		tone: 'neutral' | 'ok' | 'warn' | 'error' = 'neutral',
	) {
		const chip = document.createElement('div');
		chip.className = 'summary-chip';
		const lbl = document.createElement('span');
		lbl.className = 'summary-chip-label';
		lbl.textContent = labelText;
		const val = document.createElement('span');
		val.className = 'summary-chip-value';
		if (tone !== 'neutral') val.dataset.tone = tone;
		val.textContent = valueText;
		chip.append(lbl, val);
		return chip;
	}

	function renderDisturbanceSuite() {
		const enabledCount = disturbances.filter((d) => d.enabled).length;
		disturbanceCountBadge.textContent = String(enabledCount);
		disturbanceCountBadge.hidden = enabledCount === 0;
		clearDisturbancesBtn.disabled = disturbances.length === 0;
		exportDisturbancesBtn.disabled = enabledCount === 0;
		disturbanceHint.hidden = disturbances.length > 0;

		disturbanceSummary.replaceChildren();
		if (enabledCount > 0 && currentResult) {
			const hasTimeout = diagnostics.some((d) => d.code === 'SEGMENT_TIMEOUT');
			const deltaSec =
				baselineResult && !diffMode ? currentResult.totalDurationSeconds - baselineResult.totalDurationSeconds : null;
			const deltaText = hasTimeout
				? 'TIMEOUT'
				: deltaSec !== null
					? `${deltaSec >= 0 ? '+' : ''}${deltaSec.toFixed(2)}s`
					: `${currentResult.totalDurationSeconds.toFixed(2)}s`;
			const deltaTone = hasTimeout ? 'error' : deltaSec !== null && deltaSec > 0.25 ? 'warn' : 'ok';

			const minClear = currentResult.minClearanceMeters;
			const clearText = typeof minClear === 'number' ? `${minClear.toFixed(2)}m` : '-';
			const clearTone =
				typeof minClear === 'number'
					? minClear < 0
						? 'error'
						: minClear < currentResult.keepouts.marginMeters
							? 'warn'
							: 'ok'
					: 'neutral';
			const maxCte = currentResult.maxCrossTrackErrorMeters;
			const cteText = typeof maxCte === 'number' ? `${maxCte.toFixed(2)}m` : '-';

			disturbanceSummary.append(
				makeSummaryChip('Δ Time', deltaText, deltaTone),
				makeSummaryChip('Min Clear', clearText, clearTone),
				makeSummaryChip('Max CTE', cteText, typeof maxCte === 'number' && maxCte > 0.3 ? 'warn' : 'neutral'),
			);
			disturbanceSummary.hidden = false;
		} else {
			disturbanceSummary.hidden = true;
		}

		disturbanceList.replaceChildren();
		if (selectedDisturbanceId && !disturbances.some((d) => d.id === selectedDisturbanceId)) {
			selectedDisturbanceId = null;
		}
		disturbances.forEach((ev, index) => {
			const isSelected = ev.id === selectedDisturbanceId;
			const row = document.createElement('div');
			row.className = 'disturbance-item';
			row.setAttribute('role', 'listitem');
			row.dataset.selected = String(isSelected);
			row.dataset.enabled = String(ev.enabled);
			row.title = formatDisturbanceSummary(ev);
			row.onclick = () => {
				selectedDisturbanceId = isSelected ? null : ev.id;
				if (!isSelected && ev.kind !== 'START_OFFSET') {
					timeline.seekToTime(ev.timestampSeconds, performance.now());
					updateTelemetryUI();
				}
				renderDisturbanceSuite();
				scheduleFrame();
			};

			// The numbered dot matches the label on the field; clicking it switches the disturbance on or off
			const dot = document.createElement('button');
			dot.type = 'button';
			dot.className = 'disturbance-dot';
			dot.dataset.kind = ev.kind;
			if (dot.style) dot.style.setProperty?.('--dot', disturbanceColor(ev.kind));
			dot.textContent = String(index + 1);
			dot.setAttribute('aria-pressed', String(ev.enabled));
			dot.setAttribute(
				'aria-label',
				`${ev.enabled ? 'Turn off' : 'Turn on'} ${disturbanceKindName(ev.kind)} ${index + 1}`,
			);
			dot.title = ev.enabled ? 'On · click to turn off' : 'Off · click to turn on';
			dot.onclick = (e: MouseEvent) => {
				e.stopPropagation();
				ev.enabled = !ev.enabled;
				commitDisturbances(true);
			};

			const name = document.createElement('span');
			name.className = 'disturbance-item-name';
			name.textContent = disturbanceKindName(ev.kind);

			const when = document.createElement('span');
			when.className = 'disturbance-item-meta';
			const size = Math.hypot(ev.dxMeters, ev.dyMeters);
			when.textContent = `${ev.kind === 'START_OFFSET' ? 'start' : `${ev.timestampSeconds.toFixed(2)} s`} · ${size.toFixed(2)} m`;

			const delBtn = document.createElement('button');
			delBtn.type = 'button';
			delBtn.className = 'disturbance-item-btn';
			delBtn.setAttribute('aria-label', `Remove ${disturbanceKindName(ev.kind)} ${index + 1}`);
			delBtn.title = 'Remove (Delete)';
			delBtn.textContent = '×';
			delBtn.onclick = (e: MouseEvent) => {
				e.stopPropagation();
				removeDisturbance(ev.id);
			};

			row.append(dot, name, when, delBtn);
			disturbanceList.append(row);
			if (isSelected) disturbanceList.append(disturbanceEditor);
		});

		disturbanceEditor.replaceChildren();
		const selected = disturbances.find((d) => d.id === selectedDisturbanceId);
		if (!selected) {
			disturbanceEditor.hidden = true;
			return;
		}
		disturbanceEditor.hidden = false;

		const set = (apply: (v: number) => void) => (v: number) => {
			apply(v);
			commitDisturbances(true);
		};

		// Push and vision jump are the same gesture, so the kind is a switch on the disturbance rather than a choice up front
		if (selected.kind !== 'START_OFFSET') {
			const kindCtrl = document.createElement('div');
			kindCtrl.className = 'side-seg';
			kindCtrl.setAttribute('role', 'group');
			kindCtrl.setAttribute('aria-label', 'Kind');
			for (const kindVal of ['PUSH', 'VISION_JUMP'] as const) {
				const b = document.createElement('button');
				b.type = 'button';
				b.textContent = disturbanceKindName(kindVal);
				b.setAttribute('aria-pressed', String(selected.kind === kindVal));
				b.onclick = () => {
					setDisturbanceKind(selected, kindVal);
					commitDisturbances(true);
				};
				kindCtrl.append(b);
			}
			disturbanceEditor.append(kindCtrl);
		}

		const grid = document.createElement('div');
		grid.className = 'editor-grid';
		if (selected.kind !== 'START_OFFSET') {
			grid.append(
				makeNumberField(
					'At (s)',
					selected.timestampSeconds,
					'0.05',
					set((v) => (selected.timestampSeconds = Math.max(0, v))),
				),
			);
		}
		if (selected.kind === 'PUSH') {
			grid.append(
				makeNumberField(
					'For (s)',
					selected.durationSeconds,
					'0.05',
					set((v) => (selected.durationSeconds = Math.max(0.02, v))),
				),
			);
		}
		grid.append(
			makeNumberField(
				'Turn (°)',
				selected.dThetaDegrees,
				'5',
				set((v) => (selected.dThetaDegrees = v)),
			),
		);
		disturbanceEditor.append(grid);
	}

	function commitAlign(patch: Partial<AlignOptions>, delayMs = 0) {
		alignOptions = { ...alignOptions, ...patch };
		syncAlignPanel();
		scheduleFrame();
		if (alignSendTimer !== null) clearTimeout(alignSendTimer);
		alignSendTimer = null;
		const send = () => {
			alignSendTimer = null;
			preserveTimelineOnNextResult = true;
			vscode?.postMessage({ type: 'setAlignOptions', align: alignOptions });
		};
		if (delayMs > 0) alignSendTimer = setTimeout(send, delayMs);
		else send();
	}

	function alignRow(label: string, ...controls: HTMLElement[]): HTMLDivElement {
		const row = document.createElement('div');
		row.className = 'side-row';
		const name = document.createElement('span');
		name.className = 'side-row-label';
		name.textContent = label;
		row.append(name, ...controls);
		return row;
	}

	function alignRange(label: string, key: 'releaseMs' | 'extraComputeMs', max: number, step: number): HTMLDivElement {
		const input = document.createElement('input');
		input.type = 'range';
		input.min = '0';
		input.max = String(max);
		input.step = String(step);
		input.setAttribute('aria-label', label);
		const value = document.createElement('span');
		value.className = 'val';
		input.addEventListener('input', () => commitAlign({ [key]: Number(input.value) }, 150));
		alignControls.push(() => {
			if (document.activeElement !== input) input.value = String(alignOptions[key]);
			value.textContent = `${Math.round(alignOptions[key])} ms`;
		});
		return alignRow(label, input, value);
	}

	function alignCheck(label: string, key: 'coldJvm' | 'sweep' | 'others', detail: string): HTMLDivElement {
		const input = document.createElement('input');
		input.type = 'checkbox';
		input.setAttribute('aria-label', label);
		input.addEventListener('change', () => commitAlign({ [key]: input.checked }));
		const text = document.createElement('span');
		text.className = 'align-hint';
		text.textContent = detail;
		alignControls.push(() => (input.checked = alignOptions[key]));
		return alignRow(label, input, text);
	}

	function alignSeg<K extends 'loopMs' | 'hold'>(
		label: string,
		key: K,
		choices: ReadonlyArray<[AlignOptions[K], string]>,
	): HTMLDivElement {
		const seg = document.createElement('div');
		seg.className = 'side-seg';
		seg.setAttribute('role', 'group');
		seg.setAttribute('aria-label', label);
		for (const [choice, text] of choices) {
			const b = document.createElement('button');
			b.type = 'button';
			b.textContent = text;
			b.onclick = () => commitAlign({ [key]: choice } as Partial<AlignOptions>);
			alignControls.push(() => b.setAttribute('aria-pressed', String(alignOptions[key] === choice)));
			seg.append(b);
		}
		return alignRow(label, seg);
	}

	function alignNumber(
		label: string,
		key: 'startXMeters' | 'startYMeters' | 'startHeadingDegrees' | 'speedMetersPerSec' | 'speedAngleDegrees',
		step: string,
	): HTMLLabelElement {
		const field = makeNumberField(label, alignOptions[key], step, (v) => commitAlign({ [key]: v }));
		const input = field.querySelector('input')!;
		alignControls.push(() => {
			if (document.activeElement !== input) input.value = String(Math.round(alignOptions[key] * 1000) / 1000);
		});
		return field;
	}

	function buildAlignPanel(waits: boolean) {
		alignControls = [];
		const presets = document.createElement('div');
		presets.className = 'side-seg align-presets';
		presets.setAttribute('role', 'group');
		presets.setAttribute('aria-label', 'Press presets');
		for (const [name, preset] of Object.entries(ALIGN_PRESS_PRESETS)) {
			const b = document.createElement('button');
			b.type = 'button';
			b.textContent = name;
			b.onclick = () => commitAlign(preset);
			alignControls.push(() => b.setAttribute('aria-pressed', String(matchesAlignPreset(alignOptions, preset))));
			presets.append(b);
		}
		const grid = document.createElement('div');
		grid.className = 'editor-grid';
		grid.append(
			alignNumber('Back (m)', 'startXMeters', '0.1'),
			alignNumber('Side (m)', 'startYMeters', '0.1'),
			alignNumber('Heading (°)', 'startHeadingDegrees', '5'),
			alignNumber('Speed (m/s)', 'speedMetersPerSec', '0.1'),
			alignNumber('Aim (°)', 'speedAngleDegrees', '5'),
		);
		const hint = document.createElement('div');
		hint.className = 'align-hint';
		hint.textContent =
			'Where align is pressed. Drag the dashed robot to move it; drag the arrow tip, or Shift-drag the robot, to set its speed and aim.';
		alignPressCard.replaceChildren(presets, grid, hint);

		alignTimingCard.replaceChildren(
			...(waits ? [alignRange('Stops release', 'releaseMs', 2500, 10)] : []),
			alignRange('Extra plan', 'extraComputeMs', 200, 1),
			alignCheck('Cold JVM', 'coldJvm', '+38 ms on the first plan'),
			alignSeg('Loop (ms)', 'loopMs', [
				[20, '20'],
				[25, '25'],
				[30, '30'],
				[40, '40'],
			]),
			alignSeg('Planning', 'hold', [
				['ZERO', 'Hold zero'],
				['COAST', 'Coast'],
			]),
			alignCheck('Sweep', 'sweep', 'Time align from every start'),
			alignCheck('Others', 'others', 'Run every other placement too'),
		);
	}

	function commitModuleStart(next: ModuleStartOptions) {
		moduleStart = normalizeModuleStart(next);
		syncMotionPanel();
		preserveTimelineOnNextResult = true;
		vscode?.postMessage({ type: 'setStartModules', startModules: moduleStart });
	}

	/** Buttons in one row; `pressed` is asked again on every sync. */
	function motionSeg(
		label: string,
		buttons: ReadonlyArray<{ text: string; title: string; pressed: () => boolean; onClick: () => void }>,
	): HTMLDivElement {
		const seg = document.createElement('div');
		seg.className = 'side-seg';
		seg.setAttribute('role', 'group');
		seg.setAttribute('aria-label', label);
		for (const { text, title, pressed, onClick } of buttons) {
			const b = document.createElement('button');
			b.type = 'button';
			b.textContent = text;
			b.title = title;
			b.onclick = onClick;
			motionControls.push(() => b.setAttribute('aria-pressed', String(pressed())));
			seg.append(b);
		}
		return alignRow(label, seg);
	}

	function buildMotionPanel() {
		motionControls = [];
		const layer = (key: keyof MotionLayers, text: string, title: string) => ({
			text,
			title,
			pressed: () => motionLayers[key],
			onClick: () => {
				motionLayers = { ...motionLayers, [key]: !motionLayers[key] };
				syncMotionPanel();
				persistState();
				scheduleFrame();
			},
		});
		const angles = document.createElement('div');
		angles.className = 'editor-grid';
		for (const [i, name] of ['Front left (°)', 'Front right (°)', 'Back left (°)', 'Back right (°)'].entries()) {
			const degrees = () => Math.round(((moduleStart.angles[i] ?? 0) * 180) / Math.PI);
			const field = makeNumberField(name, degrees(), '15', (v) => {
				const next = [0, 1, 2, 3].map((j) => moduleStart.angles[j] ?? 0);
				next[i] = (v * Math.PI) / 180;
				commitModuleStart({ preset: 'CUSTOM', angles: next, speeds: moduleStart.speeds });
			});
			const input = field.querySelector('input')!;
			motionControls.push(() => {
				if (document.activeElement !== input) input.value = String(degrees());
			});
			angles.append(field);
		}
		motionControls.push(() => (angles.hidden = moduleStart.preset !== 'CUSTOM'));
		const assumed = document.createElement('div');
		assumed.className = 'align-hint';
		motionControls.push(() => {
			assumed.hidden = !currentResult?.motion?.wheelsAssumed;
		});
		assumed.textContent = 'Assumed: the real wheels can point anywhere before the robot is enabled.';
		motionOptions.replaceChildren(
			motionSeg('Show', [
				layer('expected', 'Expected', 'Predicted when each segment starts, and never updated'),
				layer('live', 'Live', 'Predicted 0.1 s ahead from what the robot is doing'),
			]),
			motionSeg(
				'Wheels',
				WHEEL_STARTS.map(([preset, text, title]) => ({
					text,
					title,
					pressed: () => moduleStart.preset === preset,
					onClick: () => commitModuleStart({ ...moduleStart, preset }),
				})),
			),
			angles,
			assumed,
		);
	}

	/** Shows the expected motion panel, with the plan, prediction and run compared per segment */
	function syncMotionPanel() {
		const motion = currentResult?.motion ?? null;
		motionSection.hidden = !motion;
		if (!currentResult || !motion) return;
		if (motionControls.length === 0) buildMotionPanel();
		for (const sync of motionControls) sync();
		const seconds = (t: number | null) => (t === null ? 'never' : `${t.toFixed(2)} s`);
		motionTimings.replaceChildren(
			...motionRows(currentResult).map((row) => {
				const line = document.createElement('div');
				line.className = 'motion-row';
				line.title = row.finish;
				const name = document.createElement('span');
				name.className = 'motion-segment';
				name.textContent = row.segmentId;
				const times = document.createElement('span');
				times.className = 'motion-times';
				times.textContent = `plan ${seconds(row.planned)} · expected ${seconds(row.expected)} · got ${seconds(row.actual)}`;
				const finish = document.createElement('span');
				finish.className = 'align-hint';
				finish.textContent = row.finish;
				line.append(name, times, finish);
				return line;
			}),
		);
	}

	/** How far the robot at the cursor is from the expected motion, at the same time and the same distance */
	function describeMotionError(sample: TrajectorySample): string {
		const expected = currentResult?.motion?.expected ?? [];
		const byTime = motionError(sample, motionAtTime(expected, sample.segmentId, sample.timestampSeconds));
		const byDistance = motionError(sample, motionAtDistance(expected, sample.segmentId, sample.progressMeters));
		const text = (e: MotionError | null) =>
			e ? `${Math.round(e.distance * 100)} cm, ${Math.round(Math.abs(e.degrees))}°` : 'not expected';
		return `Off by ${text(byTime)} at this time · ${text(byDistance)} at this distance`;
	}

	/** Shows the auto align panel for align targets, with the latest result's timings */
	function syncAlignPanel() {
		const align = currentResult?.align ?? null;
		alignSection.hidden = !align;
		modeWholeBtn.hidden = Boolean(align);
		startOffsetHint.hidden = Boolean(align);
		alignViewGroup.hidden = !align;
		viewTargetBtn.setAttribute('aria-pressed', String(alignView === 'target'));
		viewFieldBtn.setAttribute('aria-pressed', String(alignView === 'field'));
		renderAlignInstances();
		if (!align) {
			alignPanelWaits = null;
			return;
		}
		if (alignPanelWaits !== align.waits) {
			alignPanelWaits = align.waits;
			buildAlignPanel(align.waits);
		}
		for (const sync of alignControls) sync();
		alignTargetLabel.textContent = align.target;
		const seconds = (t: number | null) => (t === null ? '-' : `${t.toFixed(2)} s`);
		alignSummary.replaceChildren(
			makeSummaryChip(
				'Aligned',
				align.alignedSeconds === null ? 'never' : seconds(align.alignedSeconds),
				align.alignedSeconds === null ? 'error' : 'ok',
			),
			makeSummaryChip('Moving', seconds(align.firstActivateSeconds)),
			makeSummaryChip(
				align.droppedPlans > 0 ? 'Plans · dropped' : 'Plans',
				align.droppedPlans > 0 ? `${align.preparations} · ${align.droppedPlans}` : String(align.preparations),
				align.droppedPlans > 0 ? 'warn' : 'neutral',
			),
		);
	}

	/** One chip per placement of the target (reef branches and so on); the selected one is driven to */
	function renderAlignInstances() {
		const align = currentResult?.align;
		alignInstances.replaceChildren();
		alignInstances.hidden = !align || align.instances.length < 2;
		if (!align || align.instances.length < 2) return;
		const runs = new Map(align.others.map((run) => [run.instance, run.alignedSeconds]));
		for (const instance of align.instances) {
			const b = document.createElement('button');
			b.type = 'button';
			b.textContent = instance.name;
			const selected = instance.name === align.instance;
			b.setAttribute('aria-pressed', String(selected));
			const t = selected ? align.alignedSeconds : runs.get(instance.name);
			b.title =
				t === undefined ? instance.name : `${instance.name} · ${t === null ? 'never aligns' : `${t.toFixed(2)} s`}`;
			if (t === null) b.dataset.never = 'true';
			b.onclick = () => commitAlign({ instance: instance.name });
			alignInstances.append(b);
		}
		if (alignSummary.nextSibling !== alignInstances) alignSummary.after(alignInstances);
	}

	function setAlignView(view: 'target' | 'field') {
		if (alignView === view) return;
		alignView = view;
		persistState();
		syncAlignPanel();
		if (currentResult) camera.animateTo(fitViewport(currentResult), performance.now());
		updateFitButtonState();
		scheduleFrame();
	}
	viewTargetBtn.onclick = () => setAlignView('target');
	viewFieldBtn.onclick = () => setAlignView('field');

	/** Draws the auto align states as a lane above the timeline track */
	function renderStateLane() {
		timelineStates.replaceChildren();
		const spans = currentResult?.stateSpans ?? [];
		const total = currentResult?.totalDurationSeconds ?? 0;
		const show = spans.length > 0 && total > 0;
		timelineScrubber.dataset.hasStates = String(show);
		if (!show) return;
		for (const span of spans) {
			const lane = document.createElement('div');
			lane.className = 'timeline-state';
			const left = Math.max(0, Math.min(1, span.startSeconds / total)) * 100;
			const right = Math.max(0, Math.min(1, span.endSeconds / total)) * 100;
			if (lane.style) {
				lane.style.left = `${left.toFixed(3)}%`;
				lane.style.width = `${Math.max(0, right - left).toFixed(3)}%`;
				lane.style.setProperty?.('--state', ALIGN_STATE_COLORS[span.state] ?? 'var(--muted)');
			}
			lane.textContent = span.state.charAt(0) + span.state.slice(1).toLowerCase().replace(/_/g, ' ');
			lane.title = `${lane.textContent} ${span.startSeconds.toFixed(2)}–${span.endSeconds.toFixed(2)} s`;
			timelineStates.append(lane);
		}
	}

	function renderTimelineEvents() {
		timelineEvents.replaceChildren();
		const totalDuration = currentResult?.totalDurationSeconds ?? 0;
		if (totalDuration <= 0) return;
		for (const ev of disturbances) {
			if (!ev.enabled) continue;
			const startPct = Math.max(0, Math.min(1, ev.timestampSeconds / totalDuration)) * 100;
			if (ev.kind === 'PUSH') {
				const endPct =
					Math.max(0, Math.min(1, (ev.timestampSeconds + Math.max(0.02, ev.durationSeconds)) / totalDuration)) * 100;
				const span = document.createElement('div');
				span.className = 'timeline-event-span';
				if (span.style) {
					span.style.left = `${startPct.toFixed(3)}%`;
					span.style.width = `${Math.max(1.2, endPct - startPct).toFixed(3)}%`;
				}
				span.title = `PUSH · ${formatDisturbanceSummary(ev)}`;
				span.addEventListener?.('pointerdown', (pointerEv: PointerEvent) => {
					pointerEv.stopPropagation();
					selectedDisturbanceId = ev.id;
					setDisturbanceDrawerOpen(true);
					renderDisturbanceSuite();
					timeline.seekToTime(ev.timestampSeconds, performance.now());
					updateTelemetryUI();
					scheduleFrame();
				});
				timelineEvents.append(span);
			} else {
				const pin = document.createElement('button');
				pin.type = 'button';
				pin.className = 'timeline-event-pin';
				pin.dataset.kind = ev.kind;
				if (pin.style) {
					pin.style.left = `${startPct.toFixed(3)}%`;
				}
				pin.title = `${ev.kind} · ${formatDisturbanceSummary(ev)}`;
				pin.addEventListener?.('pointerdown', (pointerEv: PointerEvent) => {
					pointerEv.stopPropagation();
					selectedDisturbanceId = ev.id;
					setDisturbanceDrawerOpen(true);
					renderDisturbanceSuite();
					timeline.seekToTime(ev.timestampSeconds, performance.now());
					updateTelemetryUI();
					scheduleFrame();
				});
				timelineEvents.append(pin);
			}
		}
	}

	function setPlayButtonState(playing: boolean) {
		playBtn.setAttribute('aria-pressed', String(playing));
		playBtn.setAttribute('aria-label', playing ? 'Pause' : 'Play');
		playBtn.setAttribute('title', playing ? 'Pause (Space)' : 'Play (Space)');
		iconPlay.toggleAttribute?.('hidden', playing);
		iconPause.toggleAttribute?.('hidden', !playing);
	}

	function setSpeedPopoverOpen(open: boolean) {
		speedPopover.hidden = !open;
		speedBtn.setAttribute('aria-expanded', String(open));
	}

	function updateSpeedUI() {
		const currentSpeed = timeline.getSpeed();
		speedValue.textContent = `${currentSpeed}x`;
		for (const opt of document.querySelectorAll<HTMLButtonElement>('.speed-option')) {
			opt.setAttribute('aria-selected', String(Number(opt.dataset.speed) === currentSpeed));
		}
	}

	function setSegmentPopoverOpen(open: boolean) {
		segPopover.hidden = !open;
		segMenuBtn.setAttribute('aria-expanded', String(open));
	}

	/** Minimum gap kept between the top-left island and the top-right toolbar before segments collapse */
	const HUD_TOP_GAP_PX = 16;

	/**
	 * Shows segments as inline pills when they fit on the top bar with room to spare, and as a dropdown otherwise.
	 * Always measures the pill layout first so the choice tracks the current width rather than the last decision.
	 */
	function fitSegmentSelector() {
		const hasSegments = segments.length > 0;
		hudTopLeft.style.maxWidth = '';
		segGroup.hidden = false;
		segMenu.hidden = true;
		if (!hasSegments) {
			setSegmentPopoverOpen(false);
			return;
		}
		const leftEdge = hudTopLeft.getBoundingClientRect().left;
		const available = hudTopRight.getBoundingClientRect().left - HUD_TOP_GAP_PX;
		const fits = leftEdge + hudTopLeft.scrollWidth <= available;
		segGroup.hidden = !fits;
		segMenu.hidden = fits;
		if (fits) {
			setSegmentPopoverOpen(false);
		} else {
			hudTopLeft.style.maxWidth = `${Math.max(0, available - leftEdge)}px`;
		}
	}

	function setOptionsPopoverOpen(open: boolean) {
		optionsPopover.hidden = !open;
		optionsBtn.setAttribute('aria-expanded', String(open));
	}

	/** Clockwise canvas rotation that turns the target's end heading up, in the target view */
	function viewRotation(): number {
		const align = currentResult?.align;
		return align && alignView === 'target' ? align.placement.headingRadians - Math.PI / 2 : 0;
	}

	/** Where Fit goes: around the target and the press in the target view, else the whole path */
	function fitViewport(result: PreviewResult): CameraViewport {
		const align = result.align;
		if (align && alignView === 'target') {
			const heading = align.placement.headingRadians;
			return {
				centerX: align.placement.x - Math.cos(heading) * 1.8,
				centerY: align.placement.y - Math.sin(heading) * 1.8,
				spanX: 9,
				spanY: 9,
			};
		}
		return boundsToViewport(computeAutoCropBounds(result, 1.0));
	}

	function updateFitButtonState() {
		if (!currentResult) {
			fitBtn.disabled = true;
			return;
		}
		const fitVp = fitViewport(currentResult);
		const targetVp = camera.getTargetViewport();
		const atFit =
			Math.abs(targetVp.centerX - fitVp.centerX) < 1e-3 &&
			Math.abs(targetVp.centerY - fitVp.centerY) < 1e-3 &&
			Math.abs(targetVp.spanX - fitVp.spanX) < 1e-3 &&
			Math.abs(targetVp.spanY - fitVp.spanY) < 1e-3;
		fitBtn.disabled = atFit;
	}

	function persistState() {
		vscode?.setState({
			pinnedWholeAuto,
			diffMode,
			alliance,
			robotConfigId,
			playbackSpeed: timeline.getSpeed(),
			videoTelemetry,
			alignView,
			motionLayers,
		});
	}

	function setExportingState(active: boolean) {
		exportingVideo = active;
		if (exportVideoBtn.dataset) {
			exportVideoBtn.dataset.exporting = String(active);
		}
		exportVideoBtn.disabled = active || !currentResult || currentResult.trajectory.length === 0;
	}

	function updateControlsUI() {
		modeCursorBtn.setAttribute('aria-pressed', String(!pinnedWholeAuto && selectedSegmentId === null));
		modeWholeBtn.setAttribute('aria-pressed', String(pinnedWholeAuto));
		diffBtn.setAttribute('aria-pressed', String(diffMode));
		swerveBtn.setAttribute('aria-pressed', String(swerveWidgetOn));
		swerveBtn.title = swerveWidgetOn ? 'Hide swerve modules' : 'Show swerve modules';
		setPlayButtonState(timeline.isPlaying());
		updateFitButtonState();
		exportVideoBtn.disabled = exportingVideo || !currentResult || currentResult.trajectory.length === 0;

		for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-alliance]')) {
			btn.setAttribute('aria-pressed', String(btn.dataset.alliance === alliance));
		}
		for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-robot]')) {
			btn.setAttribute('aria-pressed', String(btn.dataset.robot === robotConfigId));
		}
		for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-video-telemetry]')) {
			btn.setAttribute('aria-pressed', String(btn.dataset.videoTelemetry === String(videoTelemetry)));
		}

		staleBadge.hidden = !stale;

		if ((diffMode || baselineKind === 'disturbance') && currentResult && baselineResult) {
			const delta = currentResult.totalDurationSeconds - baselineResult.totalDurationSeconds;
			const sign = delta > 1e-4 ? '+' : '';
			diffDeltaBadge.textContent = `Δ ${sign}${delta.toFixed(2)} s`;
			diffDeltaBadge.dataset.faster = String(delta < -0.005);
			diffDeltaBadge.dataset.slower = String(delta > 0.005);
			diffDeltaBadge.hidden = false;
		} else {
			diffDeltaBadge.hidden = true;
		}

		renderDisturbanceSuite();
		renderTimelineEvents();
		syncAlignPanel();
		syncMotionPanel();
		renderStateLane();

		segGroup.replaceChildren();
		segPopover.replaceChildren();
		const activeSegId = currentResult?.scope === 'SEGMENT' ? currentResult.activeSegmentId : selectedSegmentId;
		let activeSegLabel: string | null = null;
		for (const seg of segments) {
			const isActive = !pinnedWholeAuto && activeSegId === seg.id;
			if (isActive) activeSegLabel = seg.id;
			const select = () => {
				pinnedWholeAuto = false;
				selectedSegmentId = seg.id;
				setSegmentPopoverOpen(false);
				updateControlsUI();
				persistState();
				vscode?.postMessage({ type: 'setMode', pinnedWholeAuto: false, segmentId: seg.id });
			};

			const limited = !!seg.limits && seg.limits !== 'robot maximum';
			const limitsTitle = seg.limits ? `Speed limits: ${seg.limits}` : '';
			const btn = document.createElement('button');
			btn.type = 'button';
			btn.textContent = limited ? `${seg.id} · limited` : seg.id;
			btn.title = limitsTitle;
			btn.setAttribute('aria-pressed', String(isActive));
			btn.onclick = select;
			segGroup.append(btn);

			const opt = document.createElement('button');
			opt.type = 'button';
			opt.className = 'segment-option';
			opt.setAttribute('role', 'option');
			opt.textContent = seg.id;
			if (seg.limits) {
				const limits = document.createElement('span');
				limits.className = 'segment-limits';
				limits.textContent = seg.limits;
				opt.append(limits);
			}
			opt.title = limitsTitle;
			opt.setAttribute('aria-selected', String(isActive));
			opt.onclick = select;
			segPopover.append(opt);
		}
		segMenuLabel.textContent = activeSegLabel ?? 'Segment';
		segMenuBtn.setAttribute('aria-pressed', String(activeSegLabel !== null));
		fitSegmentSelector();

		diagStrip.replaceChildren();
		timelineAlerts.replaceChildren();
		timelineDiagnostics = [];
		const totalDuration = currentResult?.totalDurationSeconds ?? 0;
		const timelineEntries: { diag: DiagnosticEntry; targetSuffix: string; onSelect: () => void }[] = [];

		for (const d of diagnostics) {
			const targetSuffix = d.targetGoal
				? ` · ${d.targetGoal}`
				: d.line
					? ` · L${d.line}`
					: d.timestampSeconds !== null
						? ` · ${d.timestampSeconds.toFixed(2)}s`
						: '';
			const onSelectDiag = () => {
				const clip = findClipForDiagnostic(currentResult, d);
				if (clip) {
					focusClip(clip);
					return;
				}
				if (d.timestampSeconds !== null && Number.isFinite(d.timestampSeconds)) {
					timeline.seekToTime(d.timestampSeconds, performance.now());
					updateTelemetryUI();
					scheduleFrame();
				}
				if (d.line && d.line > 0) {
					vscode?.postMessage({ type: 'revealLine', line: d.line, sourceRevision });
				}
			};

			if (d.timestampSeconds !== null && Number.isFinite(d.timestampSeconds) && totalDuration > 0) {
				timelineEntries.push({ diag: d, targetSuffix, onSelect: onSelectDiag });
			} else {
				const pill = document.createElement('button');
				pill.type = 'button';
				pill.className = 'diag-pill';
				pill.dataset.severity = d.severity;
				pill.textContent = `${d.code}${targetSuffix}`;
				if (d.message) pill.title = d.message;
				pill.onclick = onSelectDiag;
				diagStrip.append(pill);
			}
		}

		timelineEntries.sort((a, b) => (a.diag.severity === b.diag.severity ? 0 : a.diag.severity === 'ERROR' ? 1 : -1));
		timelineScrubber.dataset.hasAlerts = String(timelineEntries.length > 0);
		for (const { diag: d, targetSuffix, onSelect } of timelineEntries) {
			timelineDiagnostics.push(d);
			const dot = document.createElement('button');
			dot.type = 'button';
			dot.className = 'timeline-alert-dot';
			dot.dataset.severity = d.severity;
			const pct = Math.max(0, Math.min(1, d.timestampSeconds! / totalDuration)) * 100;
			if (dot.style) dot.style.left = `${pct.toFixed(3)}%`;
			const label = `${d.code}${targetSuffix}${d.message ? ` — ${d.message}` : ''}`;
			dot.title = label;
			dot.setAttribute('aria-label', label);
			dot.addEventListener?.('pointerdown', (ev: PointerEvent) => ev.stopPropagation());
			dot.onclick = onSelect;
			timelineAlerts.append(dot);
		}
	}

	function createTooltipItem(
		dotColor: string,
		label: string,
		rightMeta: string,
		subText?: string,
		divider = false,
	): HTMLDivElement {
		const item = document.createElement('div');
		item.className = divider ? 'timeline-tooltip-item timeline-tooltip-divider' : 'timeline-tooltip-item';

		const row = document.createElement('div');
		row.className = 'timeline-tooltip-row';

		const title = document.createElement('div');
		title.className = 'timeline-tooltip-title';
		const dot = document.createElement('span');
		dot.className = 'timeline-tooltip-dot';
		if (dot.style) dot.style.background = dotColor;
		const text = document.createElement('span');
		text.textContent = label;
		title.append(dot, text);

		const meta = document.createElement('span');
		meta.className = 'timeline-tooltip-meta';
		meta.textContent = rightMeta;

		row.append(title, meta);
		item.append(row);

		if (subText) {
			const sub = document.createElement('div');
			sub.className = 'timeline-tooltip-sub';
			sub.textContent = subText;
			item.append(sub);
		}
		return item;
	}

	function updateTimelineHoverUI() {
		const hoverT = timeline.hoveredTimeSeconds;
		const total = currentResult?.totalDurationSeconds ?? 0;
		if (!currentResult || total <= 0 || hoverT === null || !speedPopover.hidden) {
			timelineHoverLine.hidden = true;
			timelineTooltip.hidden = true;
			return;
		}

		const hoverFraction = Math.max(0, Math.min(1, hoverT / total));
		const hoverPct = hoverFraction * 100;
		timelineHoverLine.hidden = false;
		if (timelineHoverLine.style) {
			timelineHoverLine.style.left = `${hoverPct.toFixed(3)}%`;
		}

		const scrubberRect = timelineScrubber.getBoundingClientRect();
		const widthPx = scrubberRect.width || 1;
		const hoverPx = hoverFraction * widthPx;
		const slopPx = 4 + 3;
		const hoveredAlerts = timelineDiagnostics
			.filter((d) => {
				if (d.timestampSeconds === null) return false;
				const alertPx = Math.max(0, Math.min(1, d.timestampSeconds / total)) * widthPx;
				return Math.abs(alertPx - hoverPx) <= slopPx;
			})
			.sort((a, b) => (a.timestampSeconds ?? 0) - (b.timestampSeconds ?? 0));

		const sample = sampleTrajectoryAtTime(currentResult.trajectory, hoverT);
		timelineTooltip.replaceChildren();
		if (sample) {
			const pct = Math.round(sample.slowdownRatio * 100);
			timelineTooltip.append(
				createTooltipItem(
					heatmapColor(sample.heatmapNormalized),
					sample.segmentId || 'Trajectory',
					`${sample.achievedSpeedMetersPerSec.toFixed(2)} m/s`,
					`${formatTimelineTime(hoverT)} · ${sample.limitingFactor} (${pct}%)`,
				),
			);
		}

		const maxListedAlerts = 5;
		hoveredAlerts.slice(0, maxListedAlerts).forEach((d, index) => {
			const dotColor = d.severity === 'ERROR' ? 'var(--error-fg)' : 'var(--warn-fg)';
			const target = d.targetGoal ? ` · ${d.targetGoal}` : d.line ? ` · L${d.line}` : '';
			const timeStr = d.timestampSeconds !== null ? formatTimelineTime(d.timestampSeconds) : '';
			timelineTooltip.append(
				createTooltipItem(
					dotColor,
					`${d.code}${target}`,
					timeStr,
					d.message || undefined,
					Boolean(sample) || index > 0,
				),
			);
		});
		if (hoveredAlerts.length > maxListedAlerts) {
			const more = document.createElement('div');
			more.className = 'timeline-tooltip-sub';
			more.textContent = `${hoveredAlerts.length - maxListedAlerts} more`;
			timelineTooltip.append(more);
		}

		const slopSec = (slopPx / widthPx) * total;
		const hoveredEvents = disturbances.filter((ev) => {
			if (!ev.enabled) return false;
			if (ev.kind === 'PUSH') {
				return hoverT >= ev.timestampSeconds - slopSec && hoverT <= ev.timestampSeconds + ev.durationSeconds + slopSec;
			}
			return Math.abs(hoverT - ev.timestampSeconds) <= slopSec;
		});
		for (const ev of hoveredEvents) {
			const dotColor = ev.kind === 'PUSH' ? '#f59e0b' : ev.kind === 'VISION_JUMP' ? '#38bdf8' : '#e879f9';
			timelineTooltip.append(
				createTooltipItem(
					dotColor,
					ev.kind,
					formatTimelineTime(ev.timestampSeconds),
					formatDisturbanceSummary(ev),
					Boolean(sample) || hoveredAlerts.length > 0,
				),
			);
		}

		const hasContent = Boolean(sample) || hoveredAlerts.length > 0 || hoveredEvents.length > 0;
		timelineTooltip.hidden = !hasContent;
		if (hasContent && timelineTooltip.style) {
			const tipW = timelineTooltip.offsetWidth || 160;
			const half = tipW * 0.5;
			const clampedPx = Math.max(Math.min(widthPx * 0.5, half - 8), Math.min(widthPx - half + 8, hoverPx));
			timelineTooltip.style.left = `${clampedPx.toFixed(1)}px`;
		}
	}

	function closeCursorTimeEditor() {
		if (!editingCursorTime) return;
		editingCursorTime = false;
		cursorTimeInput.hidden = true;
		cursorTimeInput.removeAttribute?.('aria-invalid');
		cursorTimeBtn.hidden = false;
	}

	function updateTelemetryUI() {
		setPlayButtonState(timeline.isPlaying());
		updateSpeedUI();

		if (!currentResult) {
			closeCursorTimeEditor();
			cursorTimeBtn.textContent = '-';
			cursorTimeBtn.disabled = true;
			cursorTimeBtn.setAttribute('aria-label', 'Current time -, go to time');
			if (cursorTimeWrap.style) cursorTimeWrap.style.width = '';
			durationReadout.textContent = '-';
			if (timelinePlayhead.style) timelinePlayhead.style.left = '0%';
			timelineHoverLine.hidden = true;
			timelineTooltip.hidden = true;
			speedReadout.textContent = '0.00 m/s';
			slowdownBadge.textContent = 'NONE · 100%';
			return;
		}
		const total = currentResult.totalDurationSeconds;
		const activeT = timeline.activeTimeSeconds();
		const playheadT = timeline.playheadTimeSeconds();
		const playheadPct = total > 0 ? Math.max(0, Math.min(100, (playheadT / total) * 100)) : 0;
		const sample = sampleTrajectoryAtTime(currentResult.trajectory, activeT);

		const formattedActive = formatTimelineTime(activeT);
		const formattedTotal = formatTimelineTime(total);
		if (cursorTimeWrap.style) {
			cursorTimeWrap.style.width = `max(3.5rem, calc(${formattedTotal.length}ch + 0.5rem))`;
		}
		cursorTimeBtn.textContent = formattedActive;
		cursorTimeBtn.disabled = false;
		cursorTimeBtn.setAttribute('aria-label', `Current time ${formattedActive}, go to time`);
		durationReadout.textContent = formattedTotal;

		if (timelinePlayhead.style) {
			timelinePlayhead.style.left = `${playheadPct.toFixed(3)}%`;
		}
		timelineSlider.setAttribute('aria-valuemax', total.toFixed(2));
		timelineSlider.setAttribute('aria-valuenow', activeT.toFixed(2));
		timelineSlider.setAttribute('aria-valuetext', formattedActive);
		updateTimelineHoverUI();

		const isScrubbing = timeline.isPlaying() || timeline.isPinned() || timeline.hoveredTimeSeconds !== null;
		if (sample && isScrubbing) {
			speedReadout.textContent = `${sample.achievedSpeedMetersPerSec.toFixed(2)} m/s`;
			const pct = Math.round(sample.slowdownRatio * 100);
			slowdownBadge.textContent = `${sample.limitingFactor} · ${pct}%`;
			motionErrorText.textContent = describeMotionError(sample);
		} else {
			const peakSpeed = currentResult.trajectory.reduce((acc, s) => Math.max(acc, s.achievedSpeedMetersPerSec), 0);
			speedReadout.textContent = `${peakSpeed.toFixed(2)} m/s`;
			const minPct = Math.round(currentResult.minSlowdownRatio * 100);
			slowdownBadge.textContent = `${currentResult.dominantLimitingFactor} · ${minPct}%`;
			motionErrorText.textContent = '';
		}
	}

	function renderNow(nowMs: number) {
		rafId = 0;
		if (timeline.isPlaying()) {
			timeline.stepPlayback(nowMs);
			updateTelemetryUI();
		}

		const vp = camera.sample(nowMs);
		let revealProgress = 1;
		if (revealActive) {
			const elapsed = Math.max(0, nowMs - revealStartMs);
			if (elapsed >= PATH_REVEAL_MS) {
				revealProgress = 1;
				revealActive = false;
			} else {
				revealProgress = elapsed / PATH_REVEAL_MS;
			}
		}

		lastTransform = renderFieldCanvas(fieldCanvas!, {
			result: drawn(currentResult),
			baselineResult: drawn(baselineResult),
			diffMode,
			disturbances,
			selectedDisturbanceId,
			pickPreview,
			showStartGrab: disturbanceDrawerOpen,
			motionLayers,
			align: currentResult?.align
				? { summary: currentResult.align, options: alignOptions, pressDrag: pressDrag ?? pendingPress }
				: null,
			viewport: vp,
			revealProgress,
			activeTimeSeconds: timeline.activeTimeSeconds(),
			activeWaypointIndex,
			animationClockMs: nowMs,
			fieldImage: fieldImageFor(currentResult),
			stale,
			fieldFade: Boolean(currentResult?.align),
			viewRotationRadians: viewRotation(),
			focusedClipId: focusedClip?.id ?? null,
			hoveredClipId,
			autofixPreview: previewCandidate,
		});
		renderMinimap(vp);
		renderSwerveWidget(vp, revealProgress);
		renderTimelineCanvas(timelineCanvas!, {
			result: currentResult,
			hoveredTimeSeconds: timeline.hoveredTimeSeconds,
			pinnedTimeSeconds: timeline.pinnedTimeSeconds,
		});

		if (camera.isTransitioning() || revealActive || timeline.isPlaying() || activeWaypointIndex !== null) {
			scheduleFrame();
		}
	}

	/**
	 * Draws the swerve overlay at the cursor. Its corner is picked again only once the camera has settled on a new
	 * view or the path changed, never while playing, so it does not jump under the pointer.
	 */
	function renderSwerveWidget(vp: CameraViewport, revealProgress: number) {
		const result = drawn(currentResult);
		const transform = lastTransform;
		if (!swerveWidgetOn || !result || !transform || result.trajectory.length === 0) {
			swerveCanvas.hidden = true;
			return;
		}
		const settled =
			!camera.isTransitioning() && !zoomActive && canvasStage.dataset.panning !== 'true' && !timeline.isPlaying();
		const key = `${resultIdentity(result)}|${vp.centerX.toFixed(3)},${vp.centerY.toFixed(3)},${vp.spanX.toFixed(3)},${vp.spanY.toFixed(3)}|${transform.widthCssPx}x${transform.heightCssPx}|${viewRotation()}`;
		if (!swerveSlot || (settled && key !== swerveSlotKey)) {
			swerveSlot = pickSwerveSlot(result, transform);
			swerveSlotKey = key;
		}
		if (!swerveSlot) {
			swerveCanvas.hidden = true;
			return;
		}
		const displayTime =
			revealProgress < 1
				? result.totalDurationSeconds * revealProgress
				: (timeline.activeTimeSeconds() ?? result.totalDurationSeconds);
		const sample = sampleTrajectoryAtTime(result.trajectory, displayTime);
		if (!sample) {
			swerveCanvas.hidden = true;
			return;
		}
		swerveCanvas.hidden = false;
		swerveCanvas.style.left = `${swerveSlot.x}px`;
		swerveCanvas.style.top = `${swerveSlot.y}px`;
		const dpr = window.devicePixelRatio || 1;
		const backing = Math.round(SWERVE_WIDGET_SIZE_PX * dpr);
		if (swerveCanvas.width !== backing || swerveCanvas.height !== backing) {
			swerveCanvas.width = backing;
			swerveCanvas.height = backing;
		}
		const ctx = swerveCanvas.getContext('2d');
		if (!ctx) return;
		ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
		ctx.clearRect(0, 0, SWERVE_WIDGET_SIZE_PX, SWERVE_WIDGET_SIZE_PX);
		let maxSpeed = swerveScaleCache.get(result);
		if (maxSpeed === undefined) {
			maxSpeed = swerveSpeedScale(result);
			swerveScaleCache.set(result, maxSpeed);
		}
		drawSwerveWidget(ctx, 0, 0, SWERVE_WIDGET_SIZE_PX, {
			sample,
			footprint: result.robotFootprint,
			maxSpeed,
			viewRotationRadians: viewRotation(),
		});
	}

	const resultIds = new WeakMap<PreviewResult, number>();
	let nextResultId = 1;
	function resultIdentity(result: PreviewResult): number {
		let id = resultIds.get(result);
		if (id === undefined) {
			id = nextResultId++;
			resultIds.set(result, id);
		}
		return id;
	}

	/** The corner whose overlay square covers the least of the path and robot, below the top bars and above the status */
	function pickSwerveSlot(result: PreviewResult, transform: ScreenTransform): SwerveWidgetSlot | null {
		const w = transform.widthCssPx;
		const h = transform.heightCssPx;
		const size = SWERVE_WIDGET_SIZE_PX;
		const m = SWERVE_WIDGET_MARGIN_PX;
		const stage = canvasStage.getBoundingClientRect();
		const below = (hud: HTMLElement) => {
			const box = hud.getBoundingClientRect();
			return box.height > 0 ? box.top + box.height - stage.top + 6 : m;
		};
		const above = (hud: HTMLElement) => {
			const box = hud.getBoundingClientRect();
			return box.height > 0 ? box.top - stage.top - 6 - size : h - m - size;
		};
		const right = w - m - size;
		const corners: SwerveWidgetSlot[] = [
			{ corner: 'bottom-right', x: right, y: h - m - size },
			{ corner: 'top-right', x: right, y: below(hudTopRight) },
			{ corner: 'top-left', x: m, y: below(hudTopLeft) },
			{ corner: 'bottom-left', x: m, y: above(hudBottomLeft) },
		];
		const slots = corners.filter((slot) => slot.x >= 0 && slot.y >= 0 && slot.y + size <= h);
		if (slots.length === 0) return null;
		const rotation = transform.rotationRadians;
		const c = Math.cos(rotation);
		const s = Math.sin(rotation);
		const toScreen = (fx: number, fy: number) => {
			const dx = transform.toScreenX(fx) - w / 2;
			const dy = transform.toScreenY(fy) - h / 2;
			return { x: w / 2 + dx * c - dy * s, y: h / 2 + dx * s + dy * c };
		};
		return pickSwerveWidgetSlot(slots, swerveWidgetAvoidPoints(result, toScreen), size);
	}

	/** Shows the zoom box while zoomActive and part of the field is out of view, with an outline of what the canvas shows */
	function renderMinimap(vp: CameraViewport) {
		const shown = lastTransform
			? visibleFieldFraction(vp, lastTransform.widthCssPx, lastTransform.heightCssPx)
			: { left: 0, top: 0, right: 1, bottom: 1 };
		const cropped = shown.left > 1e-3 || shown.top > 1e-3 || shown.right < 1 - 1e-3 || shown.bottom < 1 - 1e-3;
		const visible = zoomActive && cropped && viewRotation() === 0;
		minimap.dataset.visible = String(visible);
		if (!visible) return;
		renderFieldCanvas(minimapCanvas, {
			result: drawn(currentResult),
			viewport: FULL_FIELD_VIEWPORT,
			revealProgress: 1,
			activeTimeSeconds: timeline.activeTimeSeconds(),
			fieldImage: fieldImageFor(currentResult),
			stale: false,
		});
		minimapOutline.style.left = `${shown.left * 100}%`;
		minimapOutline.style.top = `${shown.top * 100}%`;
		minimapOutline.style.width = `${(shown.right - shown.left) * 100}%`;
		minimapOutline.style.height = `${(shown.bottom - shown.top) * 100}%`;
	}

	/** Brings the zoom box up after a manual zoom or pan; it fades ZOOM_ACTIVE_MS after the last one */
	function markZoomActive() {
		zoomActive = true;
		if (zoomActiveTimer !== null) clearTimeout(zoomActiveTimer);
		zoomActiveTimer = setTimeout(() => {
			zoomActiveTimer = null;
			zoomActive = false;
			minimap.dataset.visible = 'false';
			// The camera has settled: the swerve overlay may pick a new corner.
			scheduleFrame();
		}, ZOOM_ACTIVE_MS);
	}

	function scheduleFrame() {
		if (rafId !== 0) return;
		rafId = window.requestAnimationFrame(renderNow);
	}

	function clearPointFocus() {
		if (editZoomBackTimer !== null) clearTimeout(editZoomBackTimer);
		editZoomBackTimer = null;
		pointFocus = null;
		editedWaypointLine = null;
		refitWhenRefreshed = false;
	}

	function focusWaypoint(waypoint: WaypointEntry) {
		pointFocus = waypoint;
		camera.animateTo(computeWaypointViewport(waypoint), performance.now());
		updateFitButtonState();
	}

	/** Zooms to where the bumpers first touch, pins the timeline there, and shows the clip card. */
	function focusClip(clip: ClipEntry) {
		if (!currentResult) return;
		clearPointFocus();
		activeWaypointIndex = null;
		if (focusedClip?.id !== clip.id || fixState?.clipId !== clip.id) {
			fixState = null;
			previewCandidate = null;
		}
		focusedClip = clip;
		camera.animateTo(computeClipViewport(clip, currentResult.robotFootprint), performance.now());
		if (clip.timeSeconds !== null) {
			timeline.seekToTime(clip.timeSeconds, performance.now());
		}
		if (resultRevision === sourceRevision && clip.line !== null && clip.line > 0) {
			vscode?.postMessage({ type: 'revealLine', line: clip.line, sourceRevision });
		}
		updateFitButtonState();
		renderClipCard();
		updateTelemetryUI();
		scheduleFrame();
	}

	function fixKey(): string {
		return `${currentResult?.alliance ?? alliance}|${currentResult?.robotConfigId ?? robotConfigId}|${sourceRevision}`;
	}

	function closeClipCard() {
		focusedClip = null;
		fixState = null;
		previewCandidate = null;
		renderClipCard();
		scheduleFrame();
	}

	function requestFixes(clip: ClipEntry) {
		const key = fixKey();
		fixState = { clipId: clip.id, key, status: 'loading', candidates: [], message: null };
		previewCandidate = null;
		vscode?.postMessage({ type: 'requestAutofix', clip, key, sourceRevision });
		renderClipCard();
	}

	function clipButton(label: string, onClick: () => void, title = ''): HTMLButtonElement {
		const btn = document.createElement('button');
		btn.type = 'button';
		btn.className = 'clip-btn';
		btn.textContent = label;
		if (title) btn.title = title;
		btn.onclick = onClick;
		return btn;
	}

	/** The card for the focused clip: what it hit, then fixes on request, then undo once one is applied. */
	function renderClipCard() {
		clipCard.replaceChildren();
		if (!focusedClip && !appliedFix) {
			clipCard.hidden = true;
			return;
		}
		clipCard.hidden = false;
		if (focusedClip) {
			const clip = focusedClip;
			const head = document.createElement('div');
			head.className = 'clip-head';
			const dot = document.createElement('span');
			dot.className = 'clip-dot';
			dot.dataset.kind = clip.kind;
			const title = document.createElement('span');
			title.className = 'clip-title';
			title.textContent = clip.label;
			const close = clipButton('×', closeClipCard, 'Close');
			close.className = 'clip-btn clip-close';
			close.setAttribute('aria-label', 'Close');
			head.append(dot, title, close);
			const meta = document.createElement('div');
			meta.className = 'clip-meta';
			meta.textContent = describeClip(clip);
			clipCard.append(head, meta);

			if (clip.kind === 'PLANNED' && !fixState) {
				const fix = clipButton('Fix…', () => requestFixes(clip), stale ? 'Fix the preview errors first' : '');
				fix.disabled = stale || resultRevision !== sourceRevision;
				clipCard.append(fix);
			} else if (clip.kind === 'SIMULATED') {
				const note = document.createElement('div');
				note.className = 'clip-note';
				note.textContent = clip.withDisturbances
					? 'The planned path is clear; the robot is pushed into it.'
					: 'The planned path is clear; the robot drifts into it while following.';
				clipCard.append(note);
			}

			if (fixState && fixState.clipId === clip.id) {
				if (fixState.status === 'loading') {
					const loading = document.createElement('div');
					loading.className = 'clip-note';
					loading.textContent = 'Checking fixes in simulation…';
					clipCard.append(loading);
				} else if (fixState.status === 'error' || fixState.candidates.length === 0) {
					const none = document.createElement('div');
					none.className = 'clip-note';
					none.textContent = fixState.message ?? 'No checked fix found. Move a point or change the turn by hand.';
					clipCard.append(none);
				} else {
					const list = document.createElement('div');
					list.className = 'clip-fixes';
					list.setAttribute('role', 'list');
					for (const candidate of fixState.candidates) {
						list.append(renderCandidate(candidate));
					}
					clipCard.append(list);
				}
			}
		}
		if (appliedFix) {
			const row = document.createElement('div');
			row.className = 'clip-applied';
			const text = document.createElement('span');
			text.textContent = `Applied: ${appliedFix.title}`;
			row.append(
				text,
				clipButton('Undo autofix', () => vscode?.postMessage({ type: 'undoAutofix' })),
			);
			clipCard.append(row);
		}
	}

	function renderCandidate(candidate: AutofixCandidate): HTMLDivElement {
		const row = document.createElement('div');
		row.className = 'clip-fix';
		row.setAttribute('role', 'listitem');
		const top = document.createElement('div');
		top.className = 'clip-fix-top';
		const title = document.createElement('span');
		title.className = 'clip-fix-title';
		title.textContent = candidate.title;
		const delta = document.createElement('span');
		delta.className = 'clip-fix-delta';
		delta.textContent = formatDeltaSeconds(candidate.deltaSeconds);
		delta.title = 'Change in the whole auto’s time';
		top.append(title, delta);
		const code = document.createElement('code');
		code.className = 'clip-fix-code';
		code.textContent = candidate.code;
		row.append(top, code);
		if (candidate.note) {
			const note = document.createElement('div');
			note.className = 'clip-note';
			note.textContent = candidate.note;
			row.append(note);
		}
		if (candidate.applicable) {
			const apply = clipButton('Apply', () => vscode?.postMessage({ type: 'applyAutofix', candidate, sourceRevision }));
			apply.disabled = stale || resultRevision !== sourceRevision;
			row.append(apply);
		} else {
			const reason = document.createElement('div');
			reason.className = 'clip-note';
			reason.textContent = candidate.reason ?? 'This edit can’t be applied here.';
			row.append(
				reason,
				clipButton('Copy code', () => vscode?.postMessage({ type: 'copyText', text: candidate.code })),
			);
		}
		row.addEventListener('pointerenter', () => {
			previewCandidate = candidate;
			scheduleFrame();
		});
		row.addEventListener('pointerleave', () => {
			if (previewCandidate === candidate) previewCandidate = null;
			scheduleFrame();
		});
		return row;
	}

	function scheduleEditZoomBack() {
		if (editZoomBackTimer !== null) clearTimeout(editZoomBackTimer);
		editZoomBackTimer = setTimeout(() => {
			const wasFocused = pointFocus !== null;
			clearPointFocus();
			if (!wasFocused || !currentResult) return;
			refitWhenRefreshed = resultRevision !== sourceRevision;
			const fullVp = boundsToViewport(computeAutoCropBounds(currentResult, 1.0));
			camera.animateTo(fullVp, performance.now());
			updateFitButtonState();
			scheduleFrame();
		}, EDIT_ZOOM_HOLD_MS);
	}

	// Control event listeners
	modeCursorBtn.onclick = () => {
		const isCursorActive = !pinnedWholeAuto && selectedSegmentId === null;
		if (isCursorActive) {
			if (currentResult?.scope === 'SEGMENT' && currentResult.activeSegmentId) {
				pinnedWholeAuto = false;
				selectedSegmentId = currentResult.activeSegmentId;
			} else {
				pinnedWholeAuto = true;
				selectedSegmentId = null;
			}
		} else {
			pinnedWholeAuto = false;
			selectedSegmentId = null;
		}
		updateControlsUI();
		persistState();
		vscode?.postMessage({ type: 'setMode', pinnedWholeAuto, segmentId: selectedSegmentId });
	};
	modeWholeBtn.onclick = () => {
		pinnedWholeAuto = true;
		selectedSegmentId = null;
		updateControlsUI();
		persistState();
		vscode?.postMessage({ type: 'setMode', pinnedWholeAuto: true, segmentId: null });
	};
	swerveBtn.onclick = () => {
		swerveWidgetOn = !swerveWidgetOn;
		vscode?.postMessage({ type: 'setSwerveWidget', visible: swerveWidgetOn });
		updateControlsUI();
		scheduleFrame();
	};

	diffBtn.onclick = () => {
		diffMode = !diffMode;
		updateControlsUI();
		persistState();
		vscode?.postMessage({ type: 'setDiffMode', diffMode });
	};
	disturbancesBtn.onclick = () => {
		setDisturbanceDrawerOpen(!disturbanceDrawerOpen);
	};
	clearDisturbancesBtn.onclick = () => {
		disturbances = [];
		selectedDisturbanceId = null;
		commitDisturbances(true);
	};
	exportDisturbancesBtn.onclick = () => {
		const snippet = formatDisturbanceJunitSnippet(
			currentResult?.autoClass ?? 'Auto',
			currentResult?.activeSegmentId ?? 'WHOLE_AUTO',
			disturbances,
		);
		vscode?.postMessage({ type: 'copyText', text: snippet });
		exportDisturbancesBtn.title = 'Copied';
		exportDisturbancesBtn.dataset.done = 'true';
		setTimeout(() => {
			exportDisturbancesBtn.title = 'Copy as JUnit test';
			exportDisturbancesBtn.dataset.done = 'false';
		}, 1200);
	};
	playBtn.onclick = () => {
		timeline.togglePlay(performance.now());
		updateTelemetryUI();
		scheduleFrame();
	};
	segMenuBtn.onclick = (ev: MouseEvent) => {
		ev.stopPropagation();
		setSegmentPopoverOpen(Boolean(segPopover.hidden));
	};
	if (typeof ResizeObserver === 'function') {
		const hudObserver = new ResizeObserver(() => {
			fitSegmentSelector();
			scheduleFrame();
		});
		hudObserver.observe(canvasStage);
		hudObserver.observe(hudTopRight);
	}
	speedBtn.onclick = (ev: MouseEvent) => {
		ev.stopPropagation();
		setSpeedPopoverOpen(Boolean(speedPopover.hidden));
	};
	for (const opt of document.querySelectorAll<HTMLButtonElement>('.speed-option')) {
		opt.onclick = () => {
			const next = Number(opt.dataset.speed);
			timeline.setSpeed(next);
			setSpeedPopoverOpen(false);
			updateSpeedUI();
			persistState();
		};
	}
	cursorTimeBtn.onclick = () => {
		if (!currentResult || cursorTimeBtn.disabled) return;
		editingCursorTime = true;
		cursorTimeEditInitial = formatTimelineTime(timeline.activeTimeSeconds());
		cursorTimeInput.value = cursorTimeEditInitial;
		cursorTimeBtn.hidden = true;
		cursorTimeInput.hidden = false;
		cursorTimeInput.focus();
		cursorTimeInput.select();
	};
	cursorTimeInput.addEventListener?.('input', () => {
		cursorTimeInput.removeAttribute('aria-invalid');
	});
	cursorTimeInput.addEventListener?.('blur', () => {
		if (!editingCursorTime) return;
		const text = cursorTimeInput.value;
		const parsed = text === cursorTimeEditInitial ? undefined : parseTimelineTime(text);
		if (parsed !== undefined) {
			timeline.seekToTime(parsed, performance.now());
			updateTelemetryUI();
			scheduleFrame();
		}
		closeCursorTimeEditor();
	});
	cursorTimeInput.addEventListener?.('keydown', (ev: KeyboardEvent) => {
		if (ev.key === 'Enter') {
			const parsed = parseTimelineTime(cursorTimeInput.value);
			if (parsed === undefined) {
				cursorTimeInput.setAttribute('aria-invalid', 'true');
			} else {
				cursorTimeInput.blur();
			}
		} else if (ev.key === 'Escape') {
			ev.stopPropagation();
			cursorTimeInput.value = cursorTimeEditInitial;
			closeCursorTimeEditor();
		}
	});
	for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-alliance]')) {
		btn.onclick = () => {
			const next = btn.dataset.alliance as 'Blue' | 'Red';
			alliance = next;
			updateControlsUI();
			persistState();
			vscode?.postMessage({ type: 'setAlliance', alliance: next });
		};
	}
	for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-robot]')) {
		btn.onclick = () => {
			const next = btn.dataset.robot as '581' | '9991' | '9981';
			robotConfigId = next;
			updateControlsUI();
			persistState();
			vscode?.postMessage({ type: 'setRobot', robotConfigId: next });
		};
	}
	for (const btn of document.querySelectorAll<HTMLButtonElement>('[data-video-telemetry]')) {
		btn.onclick = () => {
			videoTelemetry = btn.dataset.videoTelemetry !== 'false';
			updateControlsUI();
			persistState();
		};
	}
	function triggerExportVideo() {
		if (exportingVideo || !currentResult || currentResult.trajectory.length === 0) return;
		setExportingState(true);
		vscode?.postMessage({
			type: 'requestVideoExport',
			suggestedFilename: buildSuggestedVideoFilename(currentResult),
		});
	}
	exportVideoBtn.onclick = triggerExportVideo;
	fitBtn.onclick = () => {
		if (!currentResult) return;
		clearPointFocus();
		const targetVp = fitViewport(currentResult);
		camera.animateTo(targetVp, performance.now());
		markZoomActive();
		updateFitButtonState();
		scheduleFrame();
	};
	el<HTMLButtonElement>('#btn-refresh').onclick = () => {
		vscode?.postMessage({ type: 'refresh' });
	};
	optionsBtn.onclick = (ev: MouseEvent) => {
		ev.stopPropagation();
		setOptionsPopoverOpen(Boolean(optionsPopover.hidden));
	};
	document.addEventListener?.('click', (ev: MouseEvent) => {
		if (optionsPopover.hidden) return;
		const target = ev.target as Node | null;
		if (target && !optionsPopover.contains(target) && !optionsBtn.contains(target)) {
			setOptionsPopoverOpen(false);
		}
	});

	// Pointer interactions on field canvas: Pick-on-path placement & gizmo dragging
	const canvasCoords = (ev: MouseEvent | PointerEvent) => {
		const rect = fieldCanvas.getBoundingClientRect();
		const raw = { px: ev.clientX - rect.left, py: ev.clientY - rect.top };
		const { px, py } = lastTransform ? lastTransform.unrotate(raw.px, raw.py) : raw;
		return {
			px,
			py,
			fieldX: lastTransform ? lastTransform.toFieldX(px) : 0,
			fieldY: lastTransform ? lastTransform.toFieldY(py) : 0,
		};
	};

	/** How close (px) a press must land to the path or the start robot to drag a disturbance off it */
	const PICK_RADIUS_PX = 12;

	/**
	 * What a press at this point would grab while the disturbance panel is open: the start robot (a start offset), or
	 * the nearest point on the path (a push, or a vision jump with Shift). Null when the press is on open field.
	 */
	const findPickTarget = (px: number, py: number, fieldX: number, fieldY: number, shift: boolean) => {
		if (!disturbanceDrawerOpen || !currentResult || !lastTransform) return null;
		const refResult = baselineResult ?? currentResult;
		const tf = lastTransform;
		const start = refResult.startPose;
		const startRadius = Math.max(PICK_RADIUS_PX, 0.35 * tf.scalePxPerMeter);
		if (!currentResult.align && Math.hypot(px - tf.toScreenX(start.x), py - tf.toScreenY(start.y)) <= startRadius) {
			return {
				kind: 'START_OFFSET' as DisturbanceKind,
				t: 0,
				x: start.x,
				y: start.y,
				headingRadians: start.headingRadians,
			};
		}
		const nearest = findNearestTrajectorySample(refResult, fieldX, fieldY);
		if (!nearest || nearest.distMeters * tf.scalePxPerMeter > PICK_RADIUS_PX) return null;
		return {
			kind: (shift ? 'VISION_JUMP' : 'PUSH') as DisturbanceKind,
			t: nearest.sample.timestampSeconds,
			x: nearest.sample.x,
			y: nearest.sample.y,
			headingRadians: nearest.sample.headingRadians,
		};
	};

	fieldCanvas.addEventListener('pointerdown', (ev: PointerEvent) => {
		if (ev.button !== 0 || !currentResult || !lastTransform) return;
		const { px, py, fieldX, fieldY } = canvasCoords(ev);

		// The velocity arrow's tip, or Shift-drag from the press robot, sets the entry speed and aim
		const align = currentResult.align;
		const pressStart = align ? (pendingPress ?? align.start) : null;
		if (
			align &&
			pressStart &&
			(hitTestAlignVelocity(align, alignOptions, lastTransform, px, py, pressStart) ||
				(ev.shiftKey && hitTestAlignPress(align, lastTransform, px, py)))
		) {
			ev.preventDefault();
			fieldCanvas.setPointerCapture?.(ev.pointerId);
			velocityDrag = {
				pointerId: ev.pointerId,
				start: { x: pressStart.x, y: pressStart.y },
				before: {
					speedMetersPerSec: alignOptions.speedMetersPerSec,
					speedAngleDegrees: alignOptions.speedAngleDegrees,
				},
				moved: false,
			};
			return;
		}

		// The dashed press robot moves where auto align is pressed
		if (currentResult.align && hitTestAlignPress(currentResult.align, lastTransform, px, py)) {
			ev.preventDefault();
			fieldCanvas.setPointerCapture?.(ev.pointerId);
			pressDrag = {
				pointerId: ev.pointerId,
				x: currentResult.align.start.x,
				y: currentResult.align.start.y,
				moved: false,
			};
			return;
		}

		const gizmoHit = hitTestDisturbanceGizmo(currentResult, lastTransform, px, py);
		if (gizmoHit) {
			ev.preventDefault();
			fieldCanvas.setPointerCapture?.(ev.pointerId);
			selectedDisturbanceId = gizmoHit.eventId;
			canvasDragState = { mode: 'gizmo', eventId: gizmoHit.eventId, part: gizmoHit.part };
			setDisturbanceDrawerOpen(true);
			renderDisturbanceSuite();
			scheduleFrame();
			return;
		}

		// On the path or the start robot, dragging pulls a disturbance off it; a press that barely moves stays a click
		// A press on a clip dot is a click that opens its card, never the start of a disturbance drag
		const onClip = currentResult && lastTransform ? hitTestClip(currentResult, lastTransform, px, py) : null;
		const target = onClip ? null : findPickTarget(px, py, fieldX, fieldY, ev.shiftKey);
		if (target) {
			ev.preventDefault();
			fieldCanvas.setPointerCapture?.(ev.pointerId);
			canvasDragState = {
				mode: 'pick',
				kind: target.kind,
				t: target.t,
				armed: false,
				startClientX: ev.clientX,
				startClientY: ev.clientY,
				anchorX: target.x,
				anchorY: target.y,
				headingRadians: target.headingRadians,
			};
			setPickPreview({ kind: target.kind, x: target.x, y: target.y, headingRadians: target.headingRadians });
			return;
		}

		// Anywhere else, pressing and dragging pans; a press that barely moves stays a click
		fieldCanvas.setPointerCapture?.(ev.pointerId);
		panDrag = { pointerId: ev.pointerId, x: ev.clientX, y: ev.clientY, moved: 0, active: false };
	});

	fieldCanvas.addEventListener('pointermove', (ev: PointerEvent) => {
		// The zoom box only switches sides past the middle, so it doesn't flicker while the pointer is near it
		const stageRect = canvasStage.getBoundingClientRect();
		const pointerFraction = (ev.clientX - stageRect.left) / Math.max(1, stageRect.width);
		if (pointerFraction > 0.6) minimap.dataset.side = 'left';
		else if (pointerFraction < 0.4) minimap.dataset.side = 'right';

		if (velocityDrag && velocityDrag.pointerId === ev.pointerId) {
			const align = currentResult?.align;
			if (align) {
				const { fieldX, fieldY } = canvasCoords(ev);
				alignOptions = {
					...alignOptions,
					...alignVelocityFromPoint(align.approachFrame, velocityDrag.start, fieldX, fieldY),
				};
				velocityDrag.moved = true;
				syncAlignPanel();
				scheduleFrame();
			}
			return;
		}

		if (pressDrag && pressDrag.pointerId === ev.pointerId) {
			const { fieldX, fieldY } = canvasCoords(ev);
			pressDrag.x = fieldX;
			pressDrag.y = fieldY;
			pressDrag.moved = true;
			scheduleFrame();
			return;
		}

		if (panDrag && panDrag.pointerId === ev.pointerId && lastTransform) {
			const dx = ev.clientX - panDrag.x;
			const dy = ev.clientY - panDrag.y;
			panDrag.x = ev.clientX;
			panDrag.y = ev.clientY;
			panDrag.moved += Math.abs(dx) + Math.abs(dy);
			if (!panDrag.active && panDrag.moved <= PAN_SLOP_PX) return;
			if (!panDrag.active) {
				panDrag.active = true;
				canvasStage.dataset.panning = 'true';
				clearPointFocus();
			}
			const scale = lastTransform.scalePxPerMeter;
			const turn = -lastTransform.rotationRadians;
			const rdx = dx * Math.cos(turn) - dy * Math.sin(turn);
			const rdy = dx * Math.sin(turn) + dy * Math.cos(turn);
			camera.panBy(-rdx / scale, rdy / scale, performance.now());
			markZoomActive();
			updateFitButtonState();
			scheduleFrame();
			return;
		}

		if (!currentResult || !lastTransform) return;
		const { px, py, fieldX, fieldY } = canvasCoords(ev);
		const refResult = baselineResult ?? currentResult;
		const hoveredClip = canvasDragState ? null : hitTestClip(currentResult, lastTransform, px, py);
		if ((hoveredClip?.id ?? null) !== hoveredClipId) {
			hoveredClipId = hoveredClip?.id ?? null;
			scheduleFrame();
		}
		if (hoveredClip) {
			const stageRect = canvasStage.getBoundingClientRect();
			clipTooltip.textContent = hoveredClip.label;
			clipTooltip.style.left = `${ev.clientX - stageRect.left + 12}px`;
			clipTooltip.style.top = `${ev.clientY - stageRect.top + 12}px`;
			clipTooltip.hidden = false;
		} else {
			clipTooltip.hidden = true;
		}
		if (fieldCanvas.style) {
			const align = currentResult.align;
			const onPress =
				align &&
				(hitTestAlignPress(align, lastTransform, px, py) ||
					hitTestAlignVelocity(align, alignOptions, lastTransform, px, py, pendingPress ?? align.start));
			fieldCanvas.style.cursor = onPress ? 'grab' : hoveredClip ? 'pointer' : '';
		}

		if (canvasDragState?.mode === 'pick') {
			const drag = canvasDragState;
			if (!drag.armed) {
				if (Math.hypot(ev.clientX - drag.startClientX, ev.clientY - drag.startClientY) <= PAN_SLOP_PX) return;
				drag.armed = true;
			}
			// Shift can be pressed or let go mid-drag to switch between a push and a vision jump
			if (drag.kind !== 'START_OFFSET') drag.kind = ev.shiftKey ? 'VISION_JUMP' : 'PUSH';
			setPickPreview({
				kind: drag.kind,
				x: drag.anchorX,
				y: drag.anchorY,
				headingRadians: drag.headingRadians,
				targetX: fieldX,
				targetY: fieldY,
			});
			return;
		}

		if (canvasDragState?.mode === 'gizmo') {
			const drag = canvasDragState;
			const targetEv = disturbances.find((d) => d.id === drag.eventId);
			const applied = currentResult.appliedDisturbances?.find((a) => a.id === drag.eventId);
			if (!targetEv || !applied) return;

			if (drag.part === 'anchor' && targetEv.kind !== 'START_OFFSET') {
				const nearest = findNearestTrajectorySample(refResult, fieldX, fieldY);
				if (nearest) {
					targetEv.timestampSeconds = Math.round(nearest.sample.timestampSeconds * 100) / 100;
					commitDisturbances(false);
				}
			} else if (drag.part === 'handle') {
				const worldDx = Math.round((fieldX - applied.beforePose.x) * 100) / 100;
				const worldDy = Math.round((fieldY - applied.beforePose.y) * 100) / 100;
				if (targetEv.frame === 'ROBOT') {
					const cos = Math.cos(-applied.beforePose.headingRadians);
					const sin = Math.sin(-applied.beforePose.headingRadians);
					targetEv.dxMeters = Math.round((worldDx * cos - worldDy * sin) * 100) / 100;
					targetEv.dyMeters = Math.round((worldDx * sin + worldDy * cos) * 100) / 100;
				} else {
					targetEv.dxMeters = worldDx;
					targetEv.dyMeters = worldDy;
				}
				syncPushKick(targetEv);
				commitDisturbances(false);
			}
			return;
		}

		// Hovering the path (or the start robot) with the panel open shows the ghost robot a drag would push from there
		// A clip dot is for clicking, not for dragging a disturbance off
		const target = canvasDragState || hoveredClip ? null : findPickTarget(px, py, fieldX, fieldY, ev.shiftKey);
		const onGizmo = hitTestDisturbanceGizmo(currentResult, lastTransform, px, py) !== null;
		if (target && !onGizmo) {
			if (
				!pickPreview ||
				pickPreview.kind !== target.kind ||
				pickPreview.x !== target.x ||
				pickPreview.y !== target.y ||
				pickPreview.targetX !== undefined
			) {
				setPickPreview({ kind: target.kind, x: target.x, y: target.y, headingRadians: target.headingRadians });
			}
		} else if (pickPreview) {
			setPickPreview(null);
		}
	});

	fieldCanvas.addEventListener('pointerleave', () => {
		clipTooltip.hidden = true;
		if (hoveredClipId !== null) {
			hoveredClipId = null;
			scheduleFrame();
		}
		if (!canvasDragState && pickPreview) setPickPreview(null);
	});

	const endPan = (ev: PointerEvent) => {
		if (!panDrag || panDrag.pointerId !== ev.pointerId) return false;
		if (panDrag.active) suppressNextCanvasClick = true;
		panDrag = null;
		canvasStage.dataset.panning = 'false';
		return true;
	};
	fieldCanvas.addEventListener('pointercancel', (ev: PointerEvent) => {
		endPan(ev);
		if (velocityDrag?.pointerId === ev.pointerId) {
			alignOptions = { ...alignOptions, ...velocityDrag.before };
			velocityDrag = null;
			syncAlignPanel();
			scheduleFrame();
		}
		if (pressDrag?.pointerId === ev.pointerId) {
			pressDrag = null;
			scheduleFrame();
		}
		if (canvasDragState?.mode === 'pick') {
			canvasDragState = null;
			setPickPreview(null);
		}
	});
	fieldCanvas.addEventListener('pointerup', (ev: PointerEvent) => {
		if (endPan(ev)) return;
		if (velocityDrag && velocityDrag.pointerId === ev.pointerId) {
			const drag = velocityDrag;
			velocityDrag = null;
			if (drag.moved) {
				suppressNextCanvasClick = true;
				commitAlign({
					speedMetersPerSec: alignOptions.speedMetersPerSec,
					speedAngleDegrees: alignOptions.speedAngleDegrees,
				});
			}
			scheduleFrame();
			return;
		}
		if (pressDrag && pressDrag.pointerId === ev.pointerId) {
			const drag = pressDrag;
			pressDrag = null;
			const align = currentResult?.align;
			if (drag.moved && align) {
				suppressNextCanvasClick = true;
				pendingPress = { x: drag.x, y: drag.y };
				const local = fieldToApproach(align.approachFrame, drag.x, drag.y);
				commitAlign({
					startXMeters: Math.round(local.x * 20) / 20,
					startYMeters: Math.round(local.y * 20) / 20,
				});
			}
			scheduleFrame();
			return;
		}
		if (!canvasDragState) return;
		const state = canvasDragState;
		canvasDragState = null;
		const { fieldX, fieldY } = canvasCoords(ev);

		if (state.mode === 'pick') {
			setPickPreview(null);
			// A press on the path that never moved is an ordinary click (waypoint focus), not a disturbance
			if (!state.armed) return;
			suppressNextCanvasClick = true;
			const dxWorld = Math.round((fieldX - state.anchorX) * 100) / 100;
			const dyWorld = Math.round((fieldY - state.anchorY) * 100) / 100;
			if (Math.hypot(dxWorld, dyWorld) < 0.05) return;
			const created = createDefaultDisturbance(state.kind, state.t);
			created.frame = 'FIELD';
			created.dxMeters = dxWorld;
			created.dyMeters = dyWorld;
			syncPushKick(created);
			disturbances = [...disturbances, created];
			selectedDisturbanceId = created.id;
			if (state.kind !== 'START_OFFSET') {
				timeline.seekToTime(state.t, performance.now());
				updateTelemetryUI();
			}
			commitDisturbances(true);
		} else {
			suppressNextCanvasClick = true;
			commitDisturbances(true);
		}
	});

	// Delete or Backspace removes the selected disturbance, so trying a handful is drag, look, delete
	window.addEventListener('keydown', (ev: KeyboardEvent) => {
		if (ev.key !== 'Delete' && ev.key !== 'Backspace') return;
		if (!selectedDisturbanceId || !disturbanceDrawerOpen) return;
		const active = document.activeElement as HTMLElement | null;
		const tag = active?.tagName;
		if (tag === 'INPUT' || tag === 'TEXTAREA' || active?.isContentEditable) return;
		ev.preventDefault();
		removeDisturbance(selectedDisturbanceId);
	});

	// Click on waypoint on field canvas -> bring cursor to it + zoom into that point
	fieldCanvas.addEventListener('click', (ev: MouseEvent) => {
		if (suppressNextCanvasClick) {
			suppressNextCanvasClick = false;
			return;
		}
		if (!currentResult || !lastTransform) return;
		const { px: clickX, py: clickY } = canvasCoords(ev);
		const instance = currentResult.align && hitTestAlignInstance(currentResult.align, lastTransform, clickX, clickY);
		if (instance) {
			commitAlign({ instance: instance.name });
			return;
		}
		const clip = hitTestClip(currentResult, lastTransform, clickX, clickY);
		if (clip) {
			focusClip(clip);
			return;
		}
		const hit = hitTestWaypoint(currentResult, lastTransform, clickX, clickY);
		if (hit) {
			activeWaypointIndex = hit.index;
			clearPointFocus();
			focusWaypoint(hit);
			scheduleEditZoomBack();
			if (resultRevision === sourceRevision && hit.sourceLine && hit.sourceLine > 0) {
				vscode?.postMessage({ type: 'revealLine', line: hit.sourceLine, sourceRevision });
			}
			scheduleFrame();
		} else {
			activeWaypointIndex = null;
			scheduleFrame();
		}
	});

	// Scroll wheel on field canvas -> zoom to cursor position
	fieldCanvas.addEventListener(
		'wheel',
		(ev: WheelEvent) => {
			ev.preventDefault();
			clearPointFocus();
			const rect = fieldCanvas.getBoundingClientRect();
			const { px: cursorX, py: cursorY } = canvasCoords(ev);
			const zoomFactor = wheelZoomFactor(ev.deltaY, ev.deltaMode, ev.ctrlKey);
			camera.zoomAtCursor(
				rect.width || fieldCanvas.width,
				rect.height || fieldCanvas.height,
				cursorX,
				cursorY,
				zoomFactor,
				performance.now(),
			);
			markZoomActive();
			updateFitButtonState();
			scheduleFrame();
		},
		{ passive: false },
	);

	const fractionFromPointer = (ev: MouseEvent | PointerEvent) => {
		const rect = timelineScrubber.getBoundingClientRect();
		if (rect.width <= 0) return 0;
		return Math.max(0, Math.min(1, (ev.clientX - rect.left) / rect.width));
	};

	timelineSlider.addEventListener('pointerdown', (ev: PointerEvent) => {
		if (ev.button !== 0) return;
		ev.preventDefault();
		timelineSlider.focus?.();
		timelineSlider.setPointerCapture?.(ev.pointerId);
		timeline.seekToFraction(fractionFromPointer(ev), performance.now());
		updateTelemetryUI();
		scheduleFrame();
	});
	timelineSlider.addEventListener('pointermove', (ev: PointerEvent) => {
		const frac = fractionFromPointer(ev);
		timeline.hoverAtFraction(frac);
		if (timelineSlider.hasPointerCapture?.(ev.pointerId)) {
			timeline.seekToFraction(frac, performance.now());
		}
		updateTelemetryUI();
		scheduleFrame();
	});
	timelineSlider.addEventListener('pointerleave', () => {
		timeline.clearHover();
		updateTelemetryUI();
		scheduleFrame();
	});
	timelineSlider.addEventListener(
		'wheel',
		(ev: WheelEvent) => {
			if (!currentResult || currentResult.totalDurationSeconds <= 0) return;
			if (ev.deltaX === 0) return;
			ev.preventDefault();
			const rect = timelineScrubber.getBoundingClientRect();
			const width = rect.width || 1;
			const natural =
				(ev as WheelEvent & { webkitDirectionInvertedFromDevice?: boolean }).webkitDirectionInvertedFromDevice ?? true;
			const delta = natural ? -ev.deltaX : ev.deltaX;
			timeline.seekByFractionDelta(delta / width, performance.now());
			updateTelemetryUI();
			scheduleFrame();
		},
		{ passive: false },
	);
	timelineSlider.addEventListener('keydown', (ev: KeyboardEvent) => {
		if (!currentResult || currentResult.totalDurationSeconds <= 0) return;
		const current = timeline.activeTimeSeconds();
		if (ev.key === 'ArrowLeft') {
			ev.preventDefault();
			timeline.seekToTime(current - 0.5, performance.now());
		} else if (ev.key === 'ArrowRight') {
			ev.preventDefault();
			timeline.seekToTime(current + 0.5, performance.now());
		} else if (ev.key === ',') {
			ev.preventDefault();
			timeline.seekToTime(current - 0.02, performance.now());
		} else if (ev.key === '.') {
			ev.preventDefault();
			timeline.seekToTime(current + 0.02, performance.now());
		} else if (ev.key === 'Home') {
			ev.preventDefault();
			timeline.seekToTime(0, performance.now());
		} else if (ev.key === 'End') {
			ev.preventDefault();
			timeline.seekToTime(currentResult.totalDurationSeconds, performance.now());
		} else if (ev.key === ' ' || ev.key === 'k' || ev.key === 'K') {
			ev.preventDefault();
			timeline.togglePlay(performance.now());
		} else if (ev.key === '[' || ev.key === '<') {
			ev.preventDefault();
			timeline.changeSpeed(-1);
			persistState();
		} else if (ev.key === ']' || ev.key === '>') {
			ev.preventDefault();
			timeline.changeSpeed(1);
			persistState();
		} else {
			return;
		}
		updateTelemetryUI();
		scheduleFrame();
	});
	window.addEventListener('click', (ev: MouseEvent) => {
		const clicked = ev.target as Node | null;
		if (!segPopover.hidden && clicked && !segMenu.contains(clicked)) {
			setSegmentPopoverOpen(false);
		}
		if (speedPopover.hidden) return;
		const target = ev.target as Node | null;
		if (target && !speedPopover.contains(target) && !speedBtn.contains(target)) {
			setSpeedPopoverOpen(false);
		}
	});
	window.addEventListener('keydown', (ev: KeyboardEvent) => {
		if (ev.key === 'Escape') {
			if (focusedClip) {
				closeClipCard();
				return;
			}
			if (canvasDragState?.mode === 'pick') {
				canvasDragState = null;
				setPickPreview(null);
				return;
			}
			if (!segPopover.hidden) {
				setSegmentPopoverOpen(false);
				return;
			}
			if (!speedPopover.hidden) {
				setSpeedPopoverOpen(false);
				return;
			}
			if (!optionsPopover.hidden) {
				setOptionsPopoverOpen(false);
				return;
			}
			if (timeline.isPinned()) {
				timeline.unpin();
				updateTelemetryUI();
				scheduleFrame();
			}
		}
	});
	window.addEventListener('resize', () => scheduleFrame());

	window.addEventListener(
		'message',
		(
			event: MessageEvent<{
				type?: string;
				result?: unknown;
				baselineResult?: unknown;
				baselineKind?: 'git' | 'disturbance' | null;
				disturbances?: DisturbanceEvent[];
				diffMode?: boolean;
				stale?: boolean;
				pinnedWholeAuto?: boolean;
				cursorLine?: number;
				editedWaypointLine?: number | null;
				sourceRevision?: number;
				segmentId?: string | null;
				diagnostics?: DiagnosticEntry[];
				robotModel?: RobotModel | null;
				robotDiagnostics?: DiagnosticEntry[];
				segments?: SegmentDescriptor[];
				lastResult?: unknown;
				align?: Partial<AlignOptions>;
				startModules?: ModuleStartOptions;
				exportRequestId?: number;
				targetFormat?: 'mp4' | 'webm';
				clipId?: string | null;
				ok?: boolean;
				candidates?: AutofixCandidate[];
				errorMessage?: string | null;
				title?: string | null;
				key?: string;
			}>,
		) => {
			const msg = event.data;
			if (!msg) return;

			if (msg.type === 'triggerVideoExport') {
				triggerExportVideo();
				return;
			}

			if (msg.type === 'robotModel') {
				robotModel = msg.robotModel ?? null;
				robotDiagnostics = msg.robotDiagnostics ?? [];
				combineDiagnostics();
				updateControlsUI();
				scheduleFrame();
				return;
			}

			if (msg.type === 'videoExportCancelled' || msg.type === 'videoExportFinished') {
				setExportingState(false);
				return;
			}

			if (msg.type === 'startVideoExport' && typeof msg.exportRequestId === 'number') {
				const exportRequestId = msg.exportRequestId;
				const targetFormat = msg.targetFormat === 'webm' ? 'webm' : 'mp4';
				if (!currentResult || currentResult.trajectory.length === 0) {
					setExportingState(false);
					vscode?.postMessage({
						type: 'videoExportError',
						exportRequestId,
						message: 'No trajectory available to export.',
					});
					return;
				}
				void (async () => {
					try {
						const startedAt = performance.now();
						const outcome = await exportPathVideo(
							{
								result: drawn(currentResult),
								baselineResult: drawn(baselineResult),
								diffMode,
								disturbances,
								fieldImage: fieldImageFor(currentResult),
								includeTelemetry: videoTelemetry,
								swerveWidgetCorner: swerveWidgetOn ? (swerveSlot?.corner ?? 'bottom-right') : null,
							},
							targetFormat,
							async (framesBase64, fps) => {
								vscode?.postMessage({
									type: 'videoExportJpegFrames',
									exportRequestId,
									fps,
									framesBase64,
									elapsedMs: Math.round(performance.now() - startedAt),
								});
							},
						);
						if (outcome) {
							vscode?.postMessage({
								type: 'videoExportEncoded',
								exportRequestId,
								encodedFormat: outcome.format,
								base64: outcome.bytesBase64,
								fps: outcome.fps,
								frameCount: outcome.frameCount,
								elapsedMs: outcome.elapsedMs,
							});
						}
					} catch (err) {
						setExportingState(false);
						vscode?.postMessage({
							type: 'videoExportError',
							exportRequestId,
							message: err instanceof Error ? err.message : String(err),
						});
					}
				})();
				return;
			}

			if (msg.type === 'autofixResult') {
				if (!fixState || fixState.key !== msg.key || fixState.key !== fixKey()) return;
				fixState = {
					clipId: fixState.clipId,
					key: fixState.key,
					status: msg.ok ? 'done' : 'error',
					candidates: msg.candidates ?? [],
					message: msg.errorMessage ?? null,
				};
				renderClipCard();
				return;
			}

			if (msg.type === 'autofixState') {
				appliedFix = msg.title ? { title: msg.title } : null;
				if (appliedFix) {
					fixState = null;
					previewCandidate = null;
				}
				renderClipCard();
				scheduleFrame();
				return;
			}

			if (msg.type === 'alignOptionsState' && msg.align) {
				alignOptions = { ...DEFAULT_ALIGN_OPTIONS, ...msg.align };
				syncAlignPanel();
				scheduleFrame();
				return;
			}

			if (msg.type === 'startModulesState') {
				moduleStart = normalizeModuleStart(msg.startModules);
				syncMotionPanel();
				return;
			}

			if (msg.type === 'disturbancesState' && Array.isArray(msg.disturbances)) {
				disturbances = msg.disturbances;
				selectedDisturbanceId = disturbances[0]?.id ?? null;
				updateControlsUI();
				scheduleFrame();
				return;
			}

			if (msg.type === 'sourceChanged' && typeof msg.sourceRevision === 'number') {
				clearPointFocus();
				focusedClip = null;
				fixState = null;
				previewCandidate = null;
				appliedFix = null;
				hoveredClipId = null;
				renderClipCard();
				sourceRevision = msg.sourceRevision;
				currentResult = baselineResult = null;
				baselineKind = null;
				if (Array.isArray(msg.disturbances)) {
					disturbances = msg.disturbances;
					selectedDisturbanceId = disturbances[0]?.id ?? null;
				}
				activeWaypointIndex = null;
				hasInitializedCamera = false;
				selectedSegmentId = null;
				segments = [];
				diagnostics = workerDiagnostics = robotDiagnostics = [];
				robotModel = null;
				stale = false;
				updateControlsUI();
				updateTelemetryUI();
				scheduleFrame();
				return;
			}

			if (msg.type === 'sourceEdited' && typeof msg.sourceRevision === 'number') {
				const canUsePreviousGeometry = resultRevision === sourceRevision;
				sourceRevision = msg.sourceRevision;
				editedWaypointLine = msg.editedWaypointLine ?? null;
				if (fixState) {
					fixState = null;
					previewCandidate = null;
					renderClipCard();
				}
				const edited =
					canUsePreviousGeometry && currentResult && editedWaypointLine !== null
						? findWaypointForSourceLine(currentResult.waypoints, editedWaypointLine)
						: null;
				if (edited) {
					activeWaypointIndex = edited.index;
					focusWaypoint(edited);
					scheduleFrame();
				}
				scheduleEditZoomBack();
				return;
			}

			if (msg.type === 'cursorLineChanged' && typeof msg.cursorLine === 'number') {
				if (pinnedWholeAuto || selectedSegmentId !== null) return;
				const matchingScope =
					currentResult?.scope === 'WHOLE_AUTO'
						? msg.segmentId == null
						: currentResult?.activeSegmentId === msg.segmentId;
				const matched =
					currentResult && matchingScope && resultRevision === msg.sourceRevision
						? findWaypointForSourceLine(currentResult.waypoints, msg.cursorLine)
						: null;
				activeWaypointIndex = matched?.index ?? null;
				scheduleFrame();
				return;
			}

			if (
				msg.type === 'previewResult' &&
				msg.result &&
				typeof msg.sourceRevision === 'number' &&
				msg.sourceRevision >= sourceRevision
			) {
				sourceRevision = resultRevision = msg.sourceRevision;
				const parsed = parsePreviewResult(msg.result);
				currentResult = parsed;
				pendingPress = null;
				baselineResult = msg.baselineResult ? parsePreviewResult(msg.baselineResult) : null;
				baselineKind = msg.baselineKind ?? (diffMode && baselineResult ? 'git' : null);
				if (Array.isArray(msg.disturbances)) {
					disturbances = msg.disturbances;
				}
				if (typeof msg.diffMode === 'boolean') {
					diffMode = msg.diffMode;
				}
				segments = parsed.segments;
				workerDiagnostics = msg.diagnostics ?? parsed.diagnostics;
				robotModel = msg.robotModel ?? null;
				robotDiagnostics = msg.robotDiagnostics ?? [];
				combineDiagnostics();
				if (focusedClip) {
					const still = findMatchingClip(parsed, focusedClip);
					focusedClip = still;
					if (fixState && (!still || fixState.key !== fixKey())) {
						fixState = null;
						previewCandidate = null;
					} else if (fixState && still) {
						fixState = { ...fixState, clipId: still.id };
					}
				}
				if (hoveredClipId && !parsed.clips.some((c) => c.id === hoveredClipId)) hoveredClipId = null;
				stale = Boolean(msg.stale);
				if (typeof msg.pinnedWholeAuto === 'boolean') {
					pinnedWholeAuto = msg.pinnedWholeAuto;
				}
				alliance = parsed.alliance === 'Red' ? 'Red' : 'Blue';
				if (parsed.robotConfigId === '581' || parsed.robotConfigId === '9991' || parsed.robotConfigId === '9981') {
					robotConfigId = parsed.robotConfigId;
				}
				const wasPinned = preserveTimelineOnNextResult && timeline.isPinned();
				const prevPinnedT = timeline.pinnedTimeSeconds;
				preserveTimelineOnNextResult = false;
				timeline.setTotalDuration(parsed.totalDurationSeconds);
				if (wasPinned && prevPinnedT !== null) {
					timeline.seekToTime(prevPinnedT, performance.now());
				} else {
					timeline.unpin();
				}

				const now = performance.now();
				const scopeKey = `${parsed.autoClass}::${parsed.scope}::${parsed.activeSegmentId}::${parsed.alliance}::${parsed.align?.instance ?? ''}`;
				const scopeChanged = scopeKey !== lastScopeKey;
				lastScopeKey = scopeKey;

				const selected =
					typeof msg.cursorLine === 'number' ? findWaypointForSourceLine(parsed.waypoints, msg.cursorLine) : null;
				activeWaypointIndex = selected?.index ?? null;
				const targetVp = fitViewport(parsed);
				const firstResult = !hasInitializedCamera;
				if (firstResult) {
					camera.snapTo(targetVp);
					hasInitializedCamera = true;
				}
				if ((scopeChanged || refitWhenRefreshed) && !firstResult) {
					pointFocus = null;
					refitWhenRefreshed = false;
					camera.animateTo(targetVp, now);
				}

				if (editZoomBackTimer !== null) {
					const existingFocus = pointFocus;
					const edited =
						editedWaypointLine !== null ? findWaypointForSourceLine(parsed.waypoints, editedWaypointLine) : null;
					const updatedFocus =
						edited ??
						(existingFocus
							? parsed.waypoints.find((wp) => wp.segmentId === existingFocus.segmentId && wp.id === existingFocus.id)
							: null);
					if (updatedFocus) focusWaypoint(updatedFocus);
				}

				if (scopeChanged || firstResult) {
					revealStartMs = now;
					revealActive = true;
				}

				renderClipCard();
				updateControlsUI();
				updateTelemetryUI();
				scheduleFrame();
			} else if (
				msg.type === 'previewStale' &&
				typeof msg.sourceRevision === 'number' &&
				msg.sourceRevision >= sourceRevision
			) {
				sourceRevision = msg.sourceRevision;
				stale = true;
				renderClipCard();
				if (msg.diagnostics) {
					workerDiagnostics = msg.diagnostics;
					combineDiagnostics();
				}
				if (msg.segments) segments = msg.segments;
				if (!currentResult && msg.lastResult) {
					try {
						currentResult = parsePreviewResult(msg.lastResult);
					} catch {
						// ignore
					}
				}
				updateControlsUI();
				updateTelemetryUI();
				scheduleFrame();
			}
		},
	);

	updateControlsUI();
	updateTelemetryUI();
	scheduleFrame();
	vscode?.postMessage({ type: 'ready' });
}

bootWebview();
