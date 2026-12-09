import type { DiagnosticEntry, RobotExtension, RobotFootprint, RobotModel, RobotSide } from './schema.ts';

/** DogLog Studio's robot config, at the workspace root. */
export const DOGLOG_CONFIG_FILE = 'doglog.jsonc';

/** Which `doglog.jsonc` robot each preview robot is drawn as. */
export const DOGLOG_ROBOT_NAMES: Record<'581' | '9991' | '9981', string | null> = {
	'581': '581 Comp Bot',
	'9991': '581 Offseason Bot',
	'9981': null,
};

/** DogLog and Java numbers further apart than this are reported. */
export const MISMATCH_TOLERANCE_METERS = 0.001;

const INCH_METERS = 0.0254;

export interface RobotModelLoad {
	/** Null when the robot is drawn from the Java numbers. */
	model: RobotModel | null;
	/** Info notes on why something is not drawn from DogLog. */
	notes: DiagnosticEntry[];
}

function note(code: string, message: string): DiagnosticEntry {
	return { severity: 'INFO', code, message, segmentId: null, targetGoal: null, timestampSeconds: null, line: null };
}

/** Parses JSON with comments and trailing commas, as DogLog Studio's config allows. */
export function parseJsonc(text: string): unknown {
	let out = '';
	let i = 0;
	while (i < text.length) {
		const c = text[i];
		if (c === '"') {
			let j = i + 1;
			while (j < text.length && text[j] !== '"') j += text[j] === '\\' ? 2 : 1;
			out += text.slice(i, j + 1);
			i = j + 1;
		} else if (c === '/' && text[i + 1] === '/') {
			while (i < text.length && text[i] !== '\n') i++;
		} else if (c === '/' && text[i + 1] === '*') {
			const end = text.indexOf('*/', i + 2);
			i = end < 0 ? text.length : end + 2;
		} else if (c === ',') {
			let j = i + 1;
			while (j < text.length && /\s/.test(text[j])) j++;
			if (text[j] !== '}' && text[j] !== ']') out += c;
			i++;
		} else {
			out += c;
			i++;
		}
	}
	return JSON.parse(out);
}

function isRecord(value: unknown): value is Record<string, unknown> {
	return typeof value === 'object' && value !== null && !Array.isArray(value);
}

function finite(value: unknown): number | null {
	return typeof value === 'number' && Number.isFinite(value) ? value : null;
}

function readExtension(name: string, part: Record<string, unknown>, notes: DiagnosticEntry[]): RobotExtension | null {
	if (part.axis !== 'x' && part.axis !== 'y') return null;
	const min = finite(part.min);
	const max = finite(part.max);
	if (min === null || max === null) return null;
	const unit = part.unit;
	if (unit !== 'meters' && unit !== 'inches') {
		notes.push(
			note(
				'DOGLOG_PART_UNIT',
				`DogLog part "${name}" slides but has no "unit" of meters or inches, so it is not drawn. Add "unit" to it in ${DOGLOG_CONFIG_FILE}.`,
			),
		);
		return null;
	}
	const origin = isRecord(part.origin) ? part.origin : {};
	const side: RobotSide =
		part.axis === 'x'
			? (finite(origin.x) ?? 0) < 0
				? 'back'
				: 'front'
			: (finite(origin.y) ?? 0) < 0
				? 'right'
				: 'left';
	return { name, side, depthMeters: Math.abs(max - min) * (unit === 'inches' ? INCH_METERS : 1) };
}

/**
 * Reads the preview robot's entry from `doglog.jsonc` text. `text` is null when the file is missing.
 * Anything that keeps the robot from being drawn from DogLog becomes an info note.
 */
export function readRobotModel(text: string | null, robotConfigId: '581' | '9991' | '9981'): RobotModelLoad {
	const notes: DiagnosticEntry[] = [];
	const robotName = DOGLOG_ROBOT_NAMES[robotConfigId];
	if (robotName === null) {
		notes.push(note('DOGLOG_ROBOT_CONFIG', `Robot ${robotConfigId} has no DogLog robot; drawn from the Java numbers.`));
		return { model: null, notes };
	}
	if (text === null) {
		notes.push(note('DOGLOG_ROBOT_CONFIG', `No ${DOGLOG_CONFIG_FILE} in the workspace; drawn from the Java numbers.`));
		return { model: null, notes };
	}
	let config: unknown;
	try {
		config = parseJsonc(text);
	} catch (error) {
		notes.push(
			note(
				'DOGLOG_ROBOT_CONFIG',
				`${DOGLOG_CONFIG_FILE} does not parse (${error instanceof Error ? error.message : String(error)}); drawn from the Java numbers.`,
			),
		);
		return { model: null, notes };
	}
	const robots = isRecord(config) && Array.isArray(config.robots) ? config.robots : [];
	const entry = robots.find((r): r is Record<string, unknown> => isRecord(r) && r.name === robotName);
	if (!entry) {
		notes.push(
			note('DOGLOG_ROBOT_CONFIG', `${DOGLOG_CONFIG_FILE} has no robot "${robotName}"; drawn from the Java numbers.`),
		);
		return { model: null, notes };
	}
	const dims = entry.dimensions;
	const square = finite(dims);
	const length = square ?? (isRecord(dims) ? finite(dims.length) : null);
	const width = square ?? (isRecord(dims) ? finite(dims.width) : null);
	if (length === null || width === null || length <= 0 || width <= 0) {
		notes.push(
			note('DOGLOG_ROBOT_CONFIG', `DogLog robot "${robotName}" has no "dimensions"; drawn from the Java numbers.`),
		);
		return { model: null, notes };
	}
	const extensions: RobotExtension[] = [];
	if (isRecord(entry.parts)) {
		for (const [name, part] of Object.entries(entry.parts)) {
			if (!isRecord(part)) continue;
			const extension = readExtension(name, part, notes);
			if (extension) extensions.push(extension);
		}
	}
	return { model: { name: robotName, lengthMeters: length, widthMeters: width, extensions }, notes };
}

function meters(value: number): string {
	return `${value.toFixed(4)} m`;
}

/**
 * Compares DogLog's bumper size and front extension with the Java numbers the worker reported, and
 * returns a `ROBOT_DIMENSIONS_MISMATCH` warning naming every quantity that differs by more than 1 mm.
 */
export function compareRobotModel(model: RobotModel | null, java: RobotFootprint): DiagnosticEntry[] {
	if (!model) return [];
	const pairs: [string, number, number][] = [
		['bumper length', model.lengthMeters, java.bumperLengthMeters],
		['bumper width', model.widthMeters, java.bumperWidthMeters],
	];
	const front = model.extensions.find((e) => e.side === 'front');
	if (front) pairs.push([`${front.name} extension`, front.depthMeters, java.intakeExtensionMeters]);
	const differing = pairs.filter(([, doglog, javaValue]) => Math.abs(doglog - javaValue) > MISMATCH_TOLERANCE_METERS);
	if (!differing.length) return [];
	return [
		{
			severity: 'WARNING',
			code: 'ROBOT_DIMENSIONS_MISMATCH',
			message: differing
				.map(([what, doglog, javaValue]) => `${what}: DogLog ${meters(doglog)}, Java ${meters(javaValue)}`)
				.join('; '),
			segmentId: null,
			targetGoal: null,
			timestampSeconds: null,
			line: null,
		},
	];
}
