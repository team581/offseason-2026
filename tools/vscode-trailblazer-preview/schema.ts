export const SCHEMA_VERSION = 3;

export interface PointEntry {
	x: number;
	y: number;
}

export interface PoseEntry {
	x: number;
	y: number;
	headingRadians: number;
	headingDegrees: number;
}

export interface SourceSpan {
	kind: 'DECLARATION' | 'HELPER_METHOD' | 'STATE_BRANCH';
	name: string;
	startLine: number;
	endLine: number;
}

export interface SegmentDescriptor {
	id: string;
	fieldName: string;
	index: number;
	declarationStartLine: number;
	declarationEndLine: number;
	relatedSpans: SourceSpan[];
	/** "robot maximum", or the speed limits the segment sets. */
	limits?: string;
}

export interface PhaseTimings {
	compileMs: number;
	planMs: number;
	simMs: number;
	totalMs: number;
}

export interface BuildIdentity {
	sourceHash: string;
	classpathHash: string;
	compiledAtEpochMs: number;
}

export interface RobotFootprint {
	wheelBaseMeters: number;
	trackWidthMeters: number;
	halfLengthMeters: number;
	halfWidthMeters: number;
	bumperLengthMeters: number;
	bumperWidthMeters: number;
	intakeExtensionMeters: number;
	frontIntakeExtentMeters: number;
	/** `[x, y]` per module, forward and left of center: front left, front right, back left, back right. */
	modulePositionsMeters?: [number, number][];
	/**
	 * Bands drawn past the bumper at full extension, from DogLog Studio's robot config. Set only by the
	 * webview; when absent the Java intake extension is drawn on the front.
	 */
	extensions?: RobotExtension[];
}

export type RobotSide = 'front' | 'back' | 'left' | 'right';

/** A sliding part drawn as a band past one side of the bumper, as deep as its travel. */
export interface RobotExtension {
	name: string;
	side: RobotSide;
	depthMeters: number;
}

/** The robot as DogLog Studio's config (`doglog.jsonc`) describes it, for drawing only. */
export interface RobotModel {
	/** The DogLog robot entry's name. */
	name: string;
	lengthMeters: number;
	widthMeters: number;
	extensions: RobotExtension[];
}

export interface WaypointEntry {
	index: number;
	segmentId: string;
	segmentIndex: number;
	id: string;
	passType: 'THROUGH' | 'STOP' | 'FINISH_THROUGH';
	x: number;
	y: number;
	withinMeters: number;
	hasHeadingTarget: boolean;
	targetHeadingRadians: number | null;
	targetHeadingDegrees: number | null;
	headingToleranceRadians: number | null;
	headingToleranceDegrees: number | null;
	explicitHeadingTolerance: boolean;
	gatePolicy: string;
	turnDirection: string;
	anchorOffsetMeters: number;
	marker: string | null;
	closestPassMeters: number;
	sourceLine: number | null;
	sourceEndLine?: number | null;
}

export interface MathPieceEntry {
	segmentId: string;
	type: 'LINE' | 'ARC' | 'SPIRAL';
	startProgress: number;
	lengthMeters: number;
	entryX: number;
	entryY: number;
	directionX: number;
	directionY: number;
	/** At the piece's start. */
	curvature: number;
	/** Curvature change per meter; nonzero only on a SPIRAL. */
	curvatureRate: number;
}

export interface SampledMathPose {
	segmentId: string;
	s: number;
	x: number;
	y: number;
	headingRadians: number;
	headingDegrees: number;
	curvature: number;
}

export interface MathPathEntry {
	totalLengthMeters: number;
	pieces: MathPieceEntry[];
	anchors: number[];
	sampledPoses: SampledMathPose[];
}

export interface KeepoutPolygon {
	id: string;
	vertices: PointEntry[];
}

export interface KeepoutSet {
	marginMeters: number;
	hardPolygons: KeepoutPolygon[];
	marginPolygons: KeepoutPolygon[];
}

export type DisturbanceKind = 'PUSH' | 'VISION_JUMP' | 'START_OFFSET';
export type DisturbanceFrame = 'FIELD' | 'ROBOT';

export interface DisturbanceEvent {
	id: string;
	enabled: boolean;
	kind: DisturbanceKind;
	frame: DisturbanceFrame;
	timestampSeconds: number;
	durationSeconds: number;
	dxMeters: number;
	dyMeters: number;
	dThetaDegrees: number;
	dvxMetersPerSec: number;
	dvyMetersPerSec: number;
	dOmegaDegreesPerSec: number;
	triggerRelatch: boolean;
}

export interface AppliedDisturbanceEntry {
	id: string;
	kind: DisturbanceKind;
	startTimeSeconds: number;
	endTimeSeconds: number;
	beforePose: PoseEntry;
	afterPose: PoseEntry;
	fieldDxMeters: number;
	fieldDyMeters: number;
	fieldDThetaDegrees: number;
	fieldDvxMetersPerSec: number;
	fieldDvyMetersPerSec: number;
	fieldDOmegaDegreesPerSec: number;
}

export interface ReplannedPathEntry {
	segmentId: string;
	geometryGeneration: number;
	timestampSeconds: number;
	poses: PoseEntry[];
}

export interface TrajectorySample {
	timestampSeconds: number;
	segmentId: string;
	segmentIndex: number;
	x: number;
	y: number;
	headingRadians: number;
	headingDegrees: number;
	vxMetersPerSec: number;
	vyMetersPerSec: number;
	omegaRadiansPerSec: number;
	commandedVxMetersPerSec: number;
	commandedVyMetersPerSec: number;
	commandedOmegaRadiansPerSec: number;
	commandedSpeedMetersPerSec: number;
	achievedSpeedMetersPerSec: number;
	maxSpeedMetersPerSec: number;
	slowdownRatio: number;
	paceSecondsPerMeter: number;
	heatmapNormalized: number;
	progressMeters: number;
	limitingFactor: string;
	status: string;
	diagnostic: string;
	geometryGeneration?: number;
	clearanceMeters?: number;
	/**
	 * `[angle, speed]` per module (front left, front right, back left, back right): robot-relative
	 * radians and m/s signed along the angle.
	 */
	commandedModules: number[];
	achievedModules: number[];
}

export interface PassedMarkerEntry {
	marker: string;
	segmentId: string;
	timestampSeconds: number;
	progressMeters: number;
	x: number;
	y: number;
}

export interface HeadingArrivalEntry {
	segmentId: string;
	goalIndex: number;
	errorRadians: number;
	errorDegrees: number;
	withinTolerance: boolean;
}

/**
 * Where the bumpers overlap a hard keepout or leave the field. PLANNED clips come from the planned
 * path and are what the author fixes; SIMULATED ones come from the simulated robot, so they include
 * tracking error and disturbances. Mirrors PreviewSchema.ClipEntry.
 */
export interface ClipEntry {
	id: string;
	kind: 'PLANNED' | 'SIMULATED';
	segmentId: string;
	/** Keepout id such as "blue-climb-tower", or "field-wall". */
	obstacleId: string;
	obstacleLabel: string;
	/** TURN when finishing the turn at either end of the clip would clear it; PATH otherwise. Planned clips only. */
	cause: 'TURN' | 'PATH' | null;
	/** "Turn clips blue climb tower", "Path clips field wall", "Robot hits red hub". */
	label: string;
	firstContact: PoseEntry;
	deepest: PoseEntry;
	depthMeters: number;
	startProgressMeters: number | null;
	endProgressMeters: number | null;
	goalIndex: number | null;
	line: number | null;
	timeSeconds: number | null;
	withDisturbances: boolean;
}

/** A text replacement: lines 1-based, columns 0-based, end exclusive. Mirrors Autofix.Edit. */
export interface AutofixEdit {
	line: number;
	column: number;
	endLine: number;
	endColumn: number;
	text: string;
}

/** A checked fix for one planned clip. Mirrors Autofix.Candidate. */
export interface AutofixCandidate {
	id: string;
	kind: string;
	title: string;
	/** The builder call(s) added or changed, as typed. */
	code: string;
	edit: AutofixEdit;
	applicable: boolean;
	reason: string | null;
	deltaSeconds: number;
	note: string | null;
	path: PointEntry[];
	/** The simulated robot with this fix where it passes the old first contact; null if none. */
	robot: PoseEntry | null;
}

export interface AutofixResponse {
	id: string | null;
	type: string;
	ok: boolean;
	clipId: string | null;
	candidates: AutofixCandidate[];
	errorMessage: string | null;
}

export interface DiagnosticEntry {
	severity: 'ERROR' | 'WARNING' | 'INFO';
	code: string;
	message: string;
	segmentId: string | null;
	targetGoal: string | null;
	timestampSeconds: number | null;
	line: number | null;
}

/** Auto align preview settings, sent with every request (ignored for autos). Mirrors PreviewSchema.AlignOptions. */
export interface AlignOptions {
	/** Where the driver presses align, in the approach frame (+x from the first point toward the final pose). */
	startXMeters: number;
	startYMeters: number;
	/** Robot heading at the press, relative to the final heading. */
	startHeadingDegrees: number;
	/** Speed at the press, aimed at the target and turned by `speedAngleDegrees`. */
	speedMetersPerSec: number;
	speedAngleDegrees: number;
	/** When the sequence may leave each intermediate stop, after the press (such as a mechanism becoming ready). */
	releaseMs: number;
	/** Extra planning time on top of the planner itself. */
	extraComputeMs: number;
	/** Adds the first-press JVM warmup to the first plan. */
	coldJvm: boolean;
	/** What the drivetrain does while nothing is planned: command zero, or keep its speed. */
	hold: 'ZERO' | 'COAST';
	loopMs: number;
	/** Also time a grid of start positions. */
	sweep: boolean;
	/** Which placement of the target to drive to, such as a reef branch ("" for the first). */
	instance: string;
	/** Also run every other placement from the same press. */
	others: boolean;
}

export const DEFAULT_ALIGN_OPTIONS: AlignOptions = {
	startXMeters: -1.8,
	startYMeters: 0.7,
	startHeadingDegrees: 0,
	speedMetersPerSec: 0,
	speedAngleDegrees: 0,
	releaseMs: 450,
	extraComputeMs: 0,
	coldJvm: false,
	hold: 'ZERO',
	loopMs: 20,
	sweep: true,
	instance: '',
	others: true,
};

export interface SweepCell {
	/** Start position in the approach frame. */
	x: number;
	y: number;
	/** Seconds from press to aligned, or null if it never aligned from there. */
	alignedSeconds: number | null;
}

export interface AlignInstance {
	name: string;
	pose: PoseEntry;
}

export interface AlignRun {
	instance: string;
	/** Every other loop's position */
	path: PointEntry[];
	alignedSeconds: number | null;
}

export interface AlignSummary {
	target: string;
	/** The placement driven to, and every placement of this target */
	instance: string;
	instances: AlignInstance[];
	waits: boolean;
	/** The target on the field; its heading is the heading the robot ends at. */
	placement: PoseEntry;
	/** Origin at the final pose; heading is the approach direction. */
	approachFrame: PoseEntry;
	start: PoseEntry;
	releaseSeconds: number;
	preparations: number;
	droppedPlans: number;
	planComputeMs: number;
	firstActivateSeconds: number | null;
	waitArrivalSeconds: number | null;
	alignedSeconds: number | null;
	sweep: SweepCell[];
	/** The other placements, driven from the same press */
	others: AlignRun[];
}

export type WheelStart = 'FORWARD' | 'SIDEWAYS' | 'TANGENT' | 'X' | 'CUSTOM';

/** Where the simulated wheels point when the preview starts. Mirrors ModuleStart. */
export interface ModuleStartOptions {
	preset: WheelStart;
	/** Robot-relative, radians: front left, front right, back left, back right. Only for CUSTOM. */
	angles: number[];
	/** m/s along each angle; empty for stopped. Only for CUSTOM. */
	speeds: number[];
}

/** One moment of a plan or prediction. Mirrors PreviewSchema.MotionSample. */
export interface MotionSample {
	segmentId: string;
	timestampSeconds: number;
	x: number;
	y: number;
	headingRadians: number;
	speedMetersPerSec: number;
	omegaRadiansPerSec: number;
	/** Distance along the auto's path; null for live predictions. */
	progressMeters: number | null;
}

/** When each step of a segment happened, in seconds after it was asked for; null if it didn't. */
export interface SegmentTimingEntry {
	segmentId: string;
	requestedAtSeconds: number;
	planReadySeconds: number | null;
	firstCommandSeconds: number | null;
	firstMovementSeconds: number | null;
	/** Close enough to the last point, or past it; a stop still has to settle. */
	finishReachedSeconds: number | null;
	positionSettledSeconds: number | null;
	headingSettledSeconds: number | null;
	completedSeconds: number | null;
	plannedSeconds: number;
	/** From the first command, unlike the times above. */
	expectedSeconds: number | null;
	requestedEndSpeed: number;
	expectedEndSpeed: number | null;
	endSpeed: number | null;
}

/** What was meant to happen, next to the trajectory that did. Mirrors PreviewSchema.MotionEntry. */
export interface MotionEntry {
	wheelStart: WheelStart;
	/** Whether the starting wheel angles are a guess. */
	wheelsAssumed: boolean;
	/** The plan's own timing, for a drive that responds at once. */
	reference: MotionSample[];
	/** Predicted when each segment started, and never updated. */
	expected: MotionSample[];
	/** Predicted a few loops before each moment, from what the robot was doing then. */
	live: MotionSample[];
	timings: SegmentTimingEntry[];
}

export interface StateSpanEntry {
	state: string;
	startSeconds: number;
	endSeconds: number;
}

export interface PreviewResult {
	schemaVersion: number;
	autoClass: string;
	scope: 'SEGMENT' | 'WHOLE_AUTO';
	activeSegmentId: string;
	segments: SegmentDescriptor[];
	robotConfigId: '581' | '9991' | '9981';
	alliance: 'Blue' | 'Red';
	seed: number;
	totalDurationSeconds: number;
	phaseTimings: PhaseTimings;
	buildIdentity: BuildIdentity;
	robotFootprint: RobotFootprint;
	startPose: PoseEntry;
	waypoints: WaypointEntry[];
	mathPath: MathPathEntry;
	keepouts: KeepoutSet;
	trajectory: TrajectorySample[];
	passedMarkers: PassedMarkerEntry[];
	headingArrivals: HeadingArrivalEntry[];
	dominantLimitingFactor: string;
	minSlowdownRatio: number;
	diagnostics: DiagnosticEntry[];
	appliedDisturbances?: AppliedDisturbanceEntry[];
	replannedPaths?: ReplannedPathEntry[];
	relatchCount?: number;
	minClearanceMeters?: number;
	maxCrossTrackErrorMeters?: number;
	/** Timeline state lane, such as the live-start preview states. */
	stateSpans?: StateSpanEntry[];
	/** Which season's field the preview ran on (2026 when absent). */
	field?: '2025' | '2026';
	/** Present when the previewed file declares segment sequences, such as an auto align target. */
	align?: AlignSummary | null;
	/** Planned and simulated clips, in auto order. */
	clips: ClipEntry[];
	/** Missing from older workers. */
	motion?: MotionEntry | null;
}

export interface WorkerResponse {
	id: string | null;
	type: string;
	ok: boolean;
	stale: boolean;
	errorCode: string | null;
	errorMessage: string | null;
	diagnostics: DiagnosticEntry[] | null;
	segments: SegmentDescriptor[] | null;
	result: PreviewResult | null;
}

export interface FieldCalibration {
	name: string;
	isFTC: boolean;
	coordinateSystem: 'wall-blue';
	imageWidthPx: number;
	imageHeightPx: number;
	topLeft: readonly [number, number];
	bottomRight: readonly [number, number];
	widthInches: number;
	heightInches: number;
	fieldLengthMeters: number;
	fieldWidthMeters: number;
}

export const FIELD_2026_CONFIG: FieldCalibration = {
	name: '2026 Field',
	isFTC: false,
	coordinateSystem: 'wall-blue',
	imageWidthPx: 3902,
	imageHeightPx: 1584,
	topLeft: [524, 95],
	bottomRight: [3378, 1489],
	widthInches: 651.22,
	heightInches: 317.677,
	fieldLengthMeters: 651.22 * 0.0254,
	fieldWidthMeters: 317.677 * 0.0254,
};

export const FIELD_2025_CONFIG: FieldCalibration = {
	name: '2025 Field (Welded)',
	isFTC: false,
	coordinateSystem: 'wall-blue',
	imageWidthPx: 3773,
	imageHeightPx: 1528,
	topLeft: [421, 91],
	bottomRight: [3352, 1437],
	widthInches: 690.875,
	heightInches: 317,
	fieldLengthMeters: 690.875 * 0.0254,
	fieldWidthMeters: 317 * 0.0254,
};

/** Field image calibration for a preview result's season. */
export function fieldCalibration(field: string | undefined): FieldCalibration {
	return field === '2025' ? FIELD_2025_CONFIG : FIELD_2026_CONFIG;
}

export interface BoundingBox {
	minX: number;
	maxX: number;
	minY: number;
	maxY: number;
}

export interface CameraViewport {
	centerX: number;
	centerY: number;
	spanX: number;
	spanY: number;
}

/** Validates and parses a versioned PreviewResult payload, rejecting mismatched schema versions. */
export function parsePreviewResult(input: unknown): PreviewResult {
	const raw = typeof input === 'string' ? (JSON.parse(input) as unknown) : input;
	if (!raw || typeof raw !== 'object') {
		throw new Error('Invalid preview payload: expected an object');
	}
	const record = raw as Record<string, unknown>;
	if (typeof record.schemaVersion !== 'number') {
		throw new Error('Missing schemaVersion in preview payload');
	}
	if (record.schemaVersion !== SCHEMA_VERSION) {
		throw new Error(
			`Unsupported schemaVersion ${String(record.schemaVersion)} (expected ${SCHEMA_VERSION}). Update the Trailblazer extension and pull the robot code so both match.`,
		);
	}
	if (typeof record.autoClass !== 'string' || typeof record.totalDurationSeconds !== 'number') {
		throw new Error('Malformed preview payload: missing required envelope fields');
	}
	return raw as PreviewResult;
}

/**
 * Converts WPILib Blue-origin field coordinates (x, y in meters) into exact pixel coordinates
 * on AdvantageScope's 2026 field image (3902 x 1584 px, coordinateSystem: "wall-blue").
 */
export function fieldMetersToImagePixels(
	xMeters: number,
	yMeters: number,
	config: FieldCalibration = FIELD_2026_CONFIG,
): { uPx: number; vPx: number } {
	const [leftPx, topPx] = config.topLeft;
	const [rightPx, bottomPx] = config.bottomRight;
	const uPx = rightPx - (xMeters / config.fieldLengthMeters) * (rightPx - leftPx);
	const vPx = topPx + (yMeters / config.fieldWidthMeters) * (bottomPx - topPx);
	return { uPx, vPx };
}

/** Inverse mapping from AdvantageScope 2026 field image pixel coordinates to Blue-origin meters. */
export function imagePixelsToFieldMeters(
	uPx: number,
	vPx: number,
	config: FieldCalibration = FIELD_2026_CONFIG,
): { xMeters: number; yMeters: number } {
	const [leftPx, topPx] = config.topLeft;
	const [rightPx, bottomPx] = config.bottomRight;
	const xMeters = ((rightPx - uPx) / (rightPx - leftPx)) * config.fieldLengthMeters;
	const yMeters = ((vPx - topPx) / (bottomPx - topPx)) * config.fieldWidthMeters;
	return { xMeters, yMeters };
}

/**
 * Computes the axis-aligned bounding box of the active path (startPose, waypoints + withinMeters,
 * mathPath, trajectory, and swept bumper/intake footprint) expanded by `paddingMeters` (~1.0 m) on all sides.
 */
export function computeAutoCropBounds(result: PreviewResult, paddingMeters = 1.0): BoundingBox {
	let minX = Number.POSITIVE_INFINITY;
	let maxX = Number.NEGATIVE_INFINITY;
	let minY = Number.POSITIVE_INFINITY;
	let maxY = Number.NEGATIVE_INFINITY;

	const includePoint = (x: number, y: number, radius = 0) => {
		if (!Number.isFinite(x) || !Number.isFinite(y)) return;
		const r = Number.isFinite(radius) && radius > 0 ? radius : 0;
		if (x - r < minX) minX = x - r;
		if (x + r > maxX) maxX = x + r;
		if (y - r < minY) minY = y - r;
		if (y + r > maxY) maxY = y + r;
	};

	const rearL = result.robotFootprint?.halfLengthMeters ?? 0.3556;
	const frontL = result.robotFootprint?.frontIntakeExtentMeters ?? result.robotFootprint?.halfLengthMeters ?? 0.3556;
	const maxLongitudinal = Math.max(rearL, frontL);
	const halfW = result.robotFootprint?.halfWidthMeters ?? 0.37465;

	const includePoseFootprint = (x: number, y: number, headingRadians: number) => {
		const absCos = Math.abs(Math.cos(headingRadians));
		const absSin = Math.abs(Math.sin(headingRadians));
		const extX = maxLongitudinal * absCos + halfW * absSin;
		const extY = maxLongitudinal * absSin + halfW * absCos;
		if (x - extX < minX) minX = x - extX;
		if (x + extX > maxX) maxX = x + extX;
		if (y - extY < minY) minY = y - extY;
		if (y + extY > maxY) maxY = y + extY;
	};

	if (result.startPose) {
		includePoseFootprint(result.startPose.x, result.startPose.y, result.startPose.headingRadians);
	}
	for (const wp of result.waypoints) {
		includePoint(wp.x, wp.y, wp.withinMeters);
	}
	for (const mp of result.mathPath.sampledPoses) {
		includePoseFootprint(mp.x, mp.y, mp.headingRadians);
	}
	for (const sample of result.trajectory) {
		includePoseFootprint(sample.x, sample.y, sample.headingRadians);
	}

	if (!Number.isFinite(minX) || !Number.isFinite(maxX)) {
		return {
			minX: 0,
			maxX: FIELD_2026_CONFIG.fieldLengthMeters,
			minY: 0,
			maxY: FIELD_2026_CONFIG.fieldWidthMeters,
		};
	}

	return {
		minX: minX - paddingMeters,
		maxX: maxX + paddingMeters,
		minY: minY - paddingMeters,
		maxY: maxY + paddingMeters,
	};
}

/** Computes a tight local camera viewport zoomed in on a single waypoint. */
export function computeWaypointViewport(
	wp: { x: number; y: number; withinMeters?: number },
	minSpanMeters = 2.7,
): CameraViewport {
	const span = Math.max(minSpanMeters, (wp.withinMeters ?? 0.3) * 5);
	return {
		centerX: wp.x,
		centerY: wp.y,
		spanX: span,
		spanY: span,
	};
}

/**
 * The camera for a clicked clip: both bumper outlines (first contact and deepest) with `paddingMeters`
 * around them, so the overlap fills the view.
 */
export function computeClipViewport(
	clip: Pick<ClipEntry, 'firstContact' | 'deepest'>,
	footprint: Pick<RobotFootprint, 'bumperLengthMeters' | 'bumperWidthMeters'>,
	paddingMeters = 0.75,
): CameraViewport {
	const half = Math.hypot(footprint.bumperLengthMeters, footprint.bumperWidthMeters) / 2;
	const minX = Math.min(clip.firstContact.x, clip.deepest.x) - half - paddingMeters;
	const maxX = Math.max(clip.firstContact.x, clip.deepest.x) + half + paddingMeters;
	const minY = Math.min(clip.firstContact.y, clip.deepest.y) - half - paddingMeters;
	const maxY = Math.max(clip.firstContact.y, clip.deepest.y) + half + paddingMeters;
	return { centerX: (minX + maxX) / 2, centerY: (minY + maxY) / 2, spanX: maxX - minX, spanY: maxY - minY };
}

/** `source` with `edit` applied. Mirrors Autofix.apply. */
export function applyAutofixEdit(source: string, edit: AutofixEdit): string {
	const offset = (line: number, column: number): number => {
		let at = 0;
		for (let l = 1; l < line; l++) {
			at = source.indexOf('\n', at) + 1;
		}
		return at + column;
	};
	return (
		source.slice(0, offset(edit.line, edit.column)) + edit.text + source.slice(offset(edit.endLine, edit.endColumn))
	);
}

/**
 * Zooms `viewport` by `zoomFactor` (< 1 zooms in, > 1 zooms out) while keeping the field
 * coordinate under `(cursorCssX, cursorCssY)` stationary on screen.
 */
export function zoomViewportAtCursor(
	viewport: CameraViewport,
	widthCssPx: number,
	heightCssPx: number,
	cursorCssX: number,
	cursorCssY: number,
	zoomFactor: number,
): CameraViewport {
	const w = Math.max(1, widthCssPx);
	const h = Math.max(1, heightCssPx);
	const oldScale = Math.min(w / Math.max(0.5, viewport.spanX), h / Math.max(0.5, viewport.spanY));
	const cx = w * 0.5;
	const cy = h * 0.5;

	const anchorFieldX = viewport.centerX + (cursorCssX - cx) / oldScale;
	const anchorFieldY = viewport.centerY - (cursorCssY - cy) / oldScale;

	const minSpan = 1.1;
	const maxSpan = FIELD_2026_CONFIG.fieldLengthMeters + 4.0;
	const factor = Math.max(0.2, Math.min(5.0, zoomFactor));
	const newSpanX = Math.max(minSpan, Math.min(maxSpan, viewport.spanX * factor));
	const newSpanY = Math.max(minSpan, Math.min(maxSpan, viewport.spanY * factor));
	const newScale = Math.min(w / newSpanX, h / newSpanY);

	return {
		centerX: anchorFieldX - (cursorCssX - cx) / newScale,
		centerY: anchorFieldY + (cursorCssY - cy) / newScale,
		spanX: newSpanX,
		spanY: newSpanY,
	};
}

/** Scroll and pinch zoom sensitivity, matching Studio's 2D field: line-mode wheels step further, pinches 5x faster */
export function wheelZoomFactor(deltaY: number, deltaMode: number, ctrlKey: boolean): number {
	const sensitivity = (deltaMode === 1 ? 0.05 : 0.002) * (ctrlKey ? 5 : 1);
	return Math.exp(deltaY * sensitivity);
}

/** The whole field, for the zoom box's overview and to keep panning from losing the field */
export const FULL_FIELD_VIEWPORT: CameraViewport = {
	centerX: FIELD_2026_CONFIG.fieldLengthMeters * 0.5,
	centerY: FIELD_2026_CONFIG.fieldWidthMeters * 0.5,
	spanX: FIELD_2026_CONFIG.fieldLengthMeters,
	spanY: FIELD_2026_CONFIG.fieldWidthMeters,
};

/** Moves `viewport` by a field-meter offset, keeping its center over the field so a drag can't lose it */
export function panViewport(viewport: CameraViewport, dxMeters: number, dyMeters: number): CameraViewport {
	const clamp = (value: number, max: number) => Math.max(0, Math.min(max, value));
	return {
		...viewport,
		centerX: clamp(viewport.centerX + dxMeters, FIELD_2026_CONFIG.fieldLengthMeters),
		centerY: clamp(viewport.centerY + dyMeters, FIELD_2026_CONFIG.fieldWidthMeters),
	};
}

/**
 * The part of the field a `widthCssPx` × `heightCssPx` canvas shows through `viewport`, as fractions of the field
 * from its top-left corner (field +y is up), clamped to the field, for the zoom box's outline.
 */
export function visibleFieldFraction(
	viewport: CameraViewport,
	widthCssPx: number,
	heightCssPx: number,
): { left: number; top: number; right: number; bottom: number } {
	const w = Math.max(1, widthCssPx);
	const h = Math.max(1, heightCssPx);
	const scale = Math.min(w / Math.max(0.5, viewport.spanX), h / Math.max(0.5, viewport.spanY));
	const halfX = w / (2 * scale);
	const halfY = h / (2 * scale);
	const length = FIELD_2026_CONFIG.fieldLengthMeters;
	const width = FIELD_2026_CONFIG.fieldWidthMeters;
	const clamp01 = (value: number) => Math.max(0, Math.min(1, value));
	return {
		left: clamp01((viewport.centerX - halfX) / length),
		right: clamp01((viewport.centerX + halfX) / length),
		top: clamp01((width - (viewport.centerY + halfY)) / width),
		bottom: clamp01((width - (viewport.centerY - halfY)) / width),
	};
}

/** Converts a BoundingBox into a CameraViewport. */
export function boundsToViewport(bounds: BoundingBox): CameraViewport {
	const spanX = Math.max(1.5, bounds.maxX - bounds.minX);
	const spanY = Math.max(1.5, bounds.maxY - bounds.minY);
	return {
		centerX: 0.5 * (bounds.minX + bounds.maxX),
		centerY: 0.5 * (bounds.minY + bounds.maxY),
		spanX,
		spanY,
	};
}

/** Strong ease-out curve matching cubic-bezier(0.23, 1, 0.32, 1) for camera and path reveal animations. */
export function easeOutQuint(t: number): number {
	const clamped = Math.max(0, Math.min(1, t));
	return 1 - Math.pow(1 - clamped, 4);
}

/** Smoothly interpolates between two camera viewports for segment/whole-auto transitions. */
export function interpolateViewport(from: CameraViewport, to: CameraViewport, progress: number): CameraViewport {
	const e = easeOutQuint(progress);
	return {
		centerX: from.centerX + (to.centerX - from.centerX) * e,
		centerY: from.centerY + (to.centerY - from.centerY) * e,
		spanX: from.spanX + (to.spanX - from.spanX) * e,
		spanY: from.spanY + (to.spanY - from.spanY) * e,
	};
}

/**
 * Maps a normalized speed ratio in [0, 1] (0 = slowest/highest pace, 1 = fastest near v_max)
 * to a continuous heatmap CSS color string (hot red/amber -> bright emerald/cyan).
 */
export function heatmapColor(normalizedSpeed: number): string {
	const t = Math.max(0, Math.min(1, Number.isFinite(normalizedSpeed) ? normalizedSpeed : 0));
	let r: number;
	let g: number;
	let b: number;
	if (t < 0.45) {
		const u = t / 0.45;
		r = Math.round(244 + (245 - 244) * u);
		g = Math.round(63 + (158 - 63) * u);
		b = Math.round(94 + (11 - 94) * u);
	} else {
		const u = (t - 0.45) / 0.55;
		r = Math.round(245 + (16 - 245) * u);
		g = Math.round(158 + (185 - 158) * u);
		b = Math.round(11 + (129 - 11) * u);
	}
	return `rgb(${r}, ${g}, ${b})`;
}

/** Interpolates or selects the trajectory sample at `timeSeconds` for timeline hover/pin scrubbing. */
export function sampleTrajectoryAtTime(
	trajectory: readonly TrajectorySample[],
	timeSeconds: number,
): TrajectorySample | null {
	if (!trajectory.length) return null;
	if (timeSeconds <= trajectory[0].timestampSeconds) return trajectory[0];
	const last = trajectory[trajectory.length - 1];
	if (timeSeconds >= last.timestampSeconds) return last;

	let lo = 0;
	let hi = trajectory.length - 1;
	while (lo <= hi) {
		const mid = (lo + hi) >> 1;
		const tMid = trajectory[mid].timestampSeconds;
		if (Math.abs(tMid - timeSeconds) < 1e-6) return trajectory[mid];
		if (tMid < timeSeconds) lo = mid + 1;
		else hi = mid - 1;
	}
	const prev = trajectory[Math.max(0, lo - 1)];
	const next = trajectory[Math.min(trajectory.length - 1, lo)];
	return Math.abs(timeSeconds - prev.timestampSeconds) <= Math.abs(next.timestampSeconds - timeSeconds) ? prev : next;
}

/**
 * Smoothly interpolates pose and telemetry along `trajectory` at `timeSeconds` for high-fps video export,
 * snapping across discontinuous vision-jump steps rather than sliding through them.
 */
export function interpolateTrajectoryAtTime(
	trajectory: readonly TrajectorySample[],
	timeSeconds: number,
): TrajectorySample | null {
	if (!trajectory.length) return null;
	if (timeSeconds <= trajectory[0].timestampSeconds) return trajectory[0];
	const last = trajectory[trajectory.length - 1];
	if (timeSeconds >= last.timestampSeconds) return last;

	let lo = 0;
	let hi = trajectory.length - 1;
	while (lo <= hi) {
		const mid = (lo + hi) >> 1;
		const tMid = trajectory[mid].timestampSeconds;
		if (Math.abs(tMid - timeSeconds) < 1e-6) return trajectory[mid];
		if (tMid < timeSeconds) lo = mid + 1;
		else hi = mid - 1;
	}
	const prev = trajectory[Math.max(0, lo - 1)];
	const next = trajectory[Math.min(trajectory.length - 1, lo)];
	const dt = next.timestampSeconds - prev.timestampSeconds;
	if (dt <= 1e-9) return prev;

	const alpha = Math.max(0, Math.min(1, (timeSeconds - prev.timestampSeconds) / dt));
	if (dt <= 0.05 && Math.hypot(next.x - prev.x, next.y - prev.y) > 0.25) {
		return alpha < 0.5 ? prev : next;
	}

	const lerp = (a: number, b: number) => a + (b - a) * alpha;
	let dTheta = next.headingRadians - prev.headingRadians;
	while (dTheta > Math.PI) dTheta -= Math.PI * 2;
	while (dTheta < -Math.PI) dTheta += Math.PI * 2;
	const headingRadians = prev.headingRadians + dTheta * alpha;
	const discrete = alpha < 0.5 ? prev : next;
	const clearanceMeters =
		typeof prev.clearanceMeters === 'number' && typeof next.clearanceMeters === 'number'
			? lerp(prev.clearanceMeters, next.clearanceMeters)
			: discrete.clearanceMeters;

	return {
		...discrete,
		timestampSeconds: timeSeconds,
		x: lerp(prev.x, next.x),
		y: lerp(prev.y, next.y),
		headingRadians,
		headingDegrees: (headingRadians * 180) / Math.PI,
		vxMetersPerSec: lerp(prev.vxMetersPerSec, next.vxMetersPerSec),
		vyMetersPerSec: lerp(prev.vyMetersPerSec, next.vyMetersPerSec),
		omegaRadiansPerSec: lerp(prev.omegaRadiansPerSec, next.omegaRadiansPerSec),
		commandedVxMetersPerSec: lerp(prev.commandedVxMetersPerSec, next.commandedVxMetersPerSec),
		commandedVyMetersPerSec: lerp(prev.commandedVyMetersPerSec, next.commandedVyMetersPerSec),
		commandedOmegaRadiansPerSec: lerp(prev.commandedOmegaRadiansPerSec, next.commandedOmegaRadiansPerSec),
		commandedSpeedMetersPerSec: lerp(prev.commandedSpeedMetersPerSec, next.commandedSpeedMetersPerSec),
		achievedSpeedMetersPerSec: lerp(prev.achievedSpeedMetersPerSec, next.achievedSpeedMetersPerSec),
		maxSpeedMetersPerSec: lerp(prev.maxSpeedMetersPerSec, next.maxSpeedMetersPerSec),
		slowdownRatio: lerp(prev.slowdownRatio, next.slowdownRatio),
		paceSecondsPerMeter: lerp(prev.paceSecondsPerMeter, next.paceSecondsPerMeter),
		heatmapNormalized: lerp(prev.heatmapNormalized, next.heatmapNormalized),
		progressMeters: lerp(prev.progressMeters, next.progressMeters),
		clearanceMeters,
	};
}

/**
 * The result with its footprint drawn from DogLog Studio's robot config: bumper size and extension bands.
 * Trailblazer's own numbers stay in the worker; this only changes what is drawn.
 */
export function applyRobotModel(result: PreviewResult, model: RobotModel | null): PreviewResult {
	if (!model) return result;
	const halfL = model.lengthMeters / 2;
	const front = model.extensions.filter((e) => e.side === 'front').reduce((m, e) => Math.max(m, e.depthMeters), 0);
	return {
		...result,
		robotFootprint: {
			...result.robotFootprint,
			halfLengthMeters: halfL,
			halfWidthMeters: model.widthMeters / 2,
			bumperLengthMeters: model.lengthMeters,
			bumperWidthMeters: model.widthMeters,
			frontIntakeExtentMeters: halfL + front,
			extensions: model.extensions,
		},
	};
}
