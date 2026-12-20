import { execFileSync } from 'node:child_process';
import * as fs from 'node:fs';
import * as path from 'node:path';
import type { AutofixEdit, ClipEntry, SegmentDescriptor, SourceSpan } from './schema';

const NON_PREVIEW_BASENAMES = new Set([
	'TrailblazerAuto.java',
	'AutoActions.java',
	'AutoSelection.java',
	'Autos.java',
	'DoNothingAuto.java',
	'BaseImperativeAuto.java',
]);

/** Walks upward from `filePath` to find the Gradle workspace root containing `settings.gradle`. */
export function discoverWorkspaceRoot(filePath: string): string {
	let dir = path.resolve(filePath);
	try {
		if (!fs.existsSync(dir) || !fs.statSync(dir).isDirectory()) {
			dir = path.dirname(dir);
		}
	} catch {
		dir = path.dirname(dir);
	}
	while (true) {
		if (
			fs.existsSync(path.join(dir, 'settings.gradle')) ||
			fs.existsSync(path.join(dir, 'settings.gradle.kts')) ||
			fs.existsSync(path.join(dir, 'gradlew'))
		) {
			return dir;
		}
		const parent = path.dirname(dir);
		if (parent === dir) {
			throw new Error(`No Gradle workspace found for ${filePath}`);
		}
		dir = parent;
	}
}

/** Detects whether a Java file defines a Trailblazer 3 autonomous routine or segment. */
export function isTrailblazerAutoFile(filePath: string, sourceText?: string): boolean {
	if (!filePath.endsWith('.java')) return false;
	const base = path.basename(filePath);
	if (NON_PREVIEW_BASENAMES.has(base)) return false;

	const text = sourceText ?? (fs.existsSync(filePath) ? fs.readFileSync(filePath, 'utf8') : '');
	if (text) {
		if (isSequenceFile(filePath, text)) return true;
		if (/abstract\s+class\s+/.test(text)) return false;
		if (
			/\bextends\s+TrailblazerAuto\b/.test(text) ||
			/\bTrailblazer\.segment\s*\(/.test(text) ||
			/\bAutoSegment\s+[A-Za-z_][A-Za-z0-9_]*\s*=/.test(text)
		) {
			return /\bAutoSegment\b/.test(text) || /\bTrailblazer\.segment\b/.test(text);
		}
		return false;
	}
	return base.endsWith('Auto.java');
}

/** A static `List<AutoSegment>` or `Map<..., List<AutoSegment>>` field: a sequence the preview starts anywhere. */
const SEQUENCE_FIELD_RE =
	/^\s*(?:(?:private|protected|public|static|final)\s+)*(?:List|Map)<[^=]*\bAutoSegment\b[^=]*>\s+([A-Za-z_][A-Za-z0-9_]*)\s*=/;

/** Detects a file that declares segment sequences, such as an auto align target. */
export function isSequenceFile(filePath: string, sourceText?: string): boolean {
	if (!filePath.endsWith('.java')) return false;
	const text = sourceText ?? (fs.existsSync(filePath) ? fs.readFileSync(filePath, 'utf8') : '');
	return text.split(/\r?\n/).some((line) => SEQUENCE_FIELD_RE.test(stripLineComment(line)));
}

/** 1-based line spans of the sequence fields in `source`, in declaration order. */
function sequenceSpans(
	lines: readonly string[],
): Array<{ name: string; startLine: number; endLine: number; body: string }> {
	const spans: Array<{ name: string; startLine: number; endLine: number; body: string }> = [];
	for (let i = 0; i < lines.length; i++) {
		const match = SEQUENCE_FIELD_RE.exec(stripLineComment(lines[i]));
		if (!match) continue;
		const body: string[] = [];
		let end = i;
		for (; end < lines.length; end++) {
			const clean = stripLineComment(lines[end]);
			body.push(clean);
			if (clean.includes(';')) break;
		}
		spans.push({ name: match[1], startLine: i + 1, endLine: end + 1, body: body.join('\n') });
		i = end;
	}
	return spans;
}

function stripLineComment(line: string): string {
	const idx = line.indexOf('//');
	return idx >= 0 ? line.slice(0, idx) : line;
}

/** Extracts 1-based line spans for AutoSegment declarations, helpers, and State switch branches. */
export function analyzeJavaSourceSpans(source: string): SegmentDescriptor[] {
	const lines = source ? source.split(/\r?\n/) : [];
	const rawSegments: Array<{
		fieldName: string;
		id: string;
		startLine: number;
		endLine: number;
		body: string;
	}> = [];
	const helpers: Array<{ name: string; startLine: number; endLine: number }> = [];
	const cases: Array<{ states: string[]; startLine: number; endLine: number; body: string }> = [];

	const segStartRe = /^\s*(?:(?:private|protected|public|static|final)\s+)*AutoSegment\s+([A-Za-z_][A-Za-z0-9_]*)\s*=/;
	const helperStartRe =
		/^\s*(?:(?:private|protected|public|static|final)\s+)*AutoSegment(?:\.Builder)?\s+([A-Za-z_][A-Za-z0-9_]*)\s*\(/;
	const caseStartRe = /^\s*case\s+([A-Za-z0-9_,\s]+?)(?:->|:)/;
	const literalIdRe = /(?:Trailblazer\.segment|returnToTrench|segment)\s*\(\s*"([^"]+)"/;
	const driveCallRe = /\bdrive(?:WithoutClearance)?\s*\(\s*([A-Za-z_][A-Za-z0-9_]*)\s*\)/g;

	for (let i = 0; i < lines.length; i++) {
		const segMatch = segStartRe.exec(lines[i]);
		if (segMatch) {
			const fieldName = segMatch[1];
			const startLine = i + 1;
			let endLine = startLine;
			let paren = 0;
			let brace = 0;
			const bodyLines: string[] = [];
			for (let j = i; j < lines.length; j++) {
				const clean = stripLineComment(lines[j]);
				bodyLines.push(clean);
				let done = false;
				for (const ch of clean) {
					if (ch === '(') paren++;
					else if (ch === ')') paren = Math.max(0, paren - 1);
					else if (ch === '{') brace++;
					else if (ch === '}') brace = Math.max(0, brace - 1);
					else if (ch === ';' && paren === 0 && brace === 0) {
						done = true;
						break;
					}
				}
				if (done) {
					endLine = j + 1;
					i = j;
					break;
				}
			}
			const body = bodyLines.join('\n');
			const idMatch = literalIdRe.exec(body);
			rawSegments.push({
				fieldName,
				id: idMatch ? idMatch[1] : fieldName,
				startLine,
				endLine,
				body,
			});
			continue;
		}

		const helperMatch = helperStartRe.exec(lines[i]);
		if (helperMatch) {
			const name = helperMatch[1];
			const startLine = i + 1;
			let endLine = startLine;
			let brace = 0;
			let seenBrace = false;
			for (let j = i; j < lines.length; j++) {
				const clean = stripLineComment(lines[j]);
				for (const ch of clean) {
					if (ch === '{') {
						brace++;
						seenBrace = true;
					} else if (ch === '}') {
						brace--;
					}
				}
				if (seenBrace && brace <= 0) {
					endLine = j + 1;
					i = j;
					break;
				}
			}
			helpers.push({ name, startLine, endLine });
		}
	}

	for (let i = 0; i < lines.length; i++) {
		const cleanFirst = stripLineComment(lines[i]);
		const caseMatch = caseStartRe.exec(cleanFirst);
		if (!caseMatch) continue;
		const states = caseMatch[1]
			.split(',')
			.map((s) => s.trim().split('.').pop()?.trim() ?? '')
			.filter(Boolean);
		if (!states.length) continue;

		const startLine = i + 1;
		let endLine = startLine;
		const arrowIdx = cleanFirst.indexOf('->');
		const afterCase = arrowIdx >= 0 ? cleanFirst.slice(arrowIdx + 2) : cleanFirst;
		const bodyLines: string[] = [];

		if (afterCase.includes('{')) {
			let brace = 0;
			let seen = false;
			for (let j = i; j < lines.length; j++) {
				const clean = stripLineComment(lines[j]);
				bodyLines.push(clean);
				for (const ch of clean) {
					if (ch === '{') {
						brace++;
						seen = true;
					} else if (ch === '}') {
						brace--;
					}
				}
				if (seen && brace <= 0) {
					endLine = j + 1;
					break;
				}
			}
		} else {
			for (let j = i; j < lines.length; j++) {
				const clean = stripLineComment(lines[j]);
				bodyLines.push(clean);
				if (clean.includes(';')) {
					endLine = j + 1;
					break;
				}
			}
		}
		cases.push({ states, startLine, endLine, body: bodyLines.join('\n') });
	}

	const stateToFields = new Map<string, Set<string>>();
	for (const c of cases) {
		driveCallRe.lastIndex = 0;
		let m: RegExpExecArray | null;
		while ((m = driveCallRe.exec(c.body)) !== null) {
			const fieldName = m[1];
			for (const st of c.states) {
				let set = stateToFields.get(st);
				if (!set) {
					set = new Set();
					stateToFields.set(st, set);
				}
				set.add(fieldName);
			}
		}
	}

	const sequences = sequenceSpans(lines);
	if (sequences.length > 0) {
		// A cursor inside a segment previews the first sequence that drives it.
		return sequences.map((span, index) => ({
			id: span.name,
			fieldName: span.name,
			index,
			declarationStartLine: span.startLine,
			declarationEndLine: span.endLine,
			relatedSpans: [
				{ kind: 'DECLARATION', name: span.name, startLine: span.startLine, endLine: span.endLine },
				...rawSegments
					.filter((seg) => new RegExp(`\\b${seg.fieldName}\\b`).test(span.body))
					.map((seg) => ({
						kind: 'HELPER_METHOD' as const,
						name: seg.fieldName,
						startLine: seg.startLine,
						endLine: seg.endLine,
					})),
			],
		}));
	}

	return rawSegments.map((seg, index) => {
		const relatedSpans: SourceSpan[] = [
			{
				kind: 'DECLARATION',
				name: seg.fieldName,
				startLine: seg.startLine,
				endLine: seg.endLine,
			},
		];
		for (const h of helpers) {
			const callRe = new RegExp(`\\b${h.name}\\s*\\(`);
			if (callRe.test(seg.body)) {
				relatedSpans.push({
					kind: 'HELPER_METHOD',
					name: h.name,
					startLine: h.startLine,
					endLine: h.endLine,
				});
			}
		}
		for (const c of cases) {
			const matchedState = c.states.find((st) => stateToFields.get(st)?.has(seg.fieldName));
			if (matchedState) {
				relatedSpans.push({
					kind: 'STATE_BRANCH',
					name: matchedState,
					startLine: c.startLine,
					endLine: c.endLine,
				});
			}
		}
		return {
			id: seg.id,
			fieldName: seg.fieldName,
			index,
			declarationStartLine: seg.startLine,
			declarationEndLine: seg.endLine,
			relatedSpans,
		};
	});
}

/**
 * Resolves the target preview scope (`SEGMENT` vs `WHOLE_AUTO`) and `segmentId` from the editor
 * cursor line (1-based) and whether `Whole Auto` mode is pinned.
 */
export function resolveCursorTarget(
	segments: readonly SegmentDescriptor[],
	cursorLine: number,
	pinnedWholeAuto: boolean,
	previousSegmentId?: string | null,
): { scope: 'SEGMENT' | 'WHOLE_AUTO'; segmentId: string | null } {
	if (pinnedWholeAuto || cursorLine <= 0 || segments.length === 0) {
		return { scope: 'WHOLE_AUTO', segmentId: null };
	}

	for (const seg of segments) {
		if (
			seg.declarationStartLine > 0 &&
			cursorLine >= seg.declarationStartLine &&
			cursorLine <= seg.declarationEndLine
		) {
			return { scope: 'SEGMENT', segmentId: seg.id };
		}
	}

	const stateMatches = segments.filter((seg) =>
		seg.relatedSpans.some((sp) => sp.kind === 'STATE_BRANCH' && cursorLine >= sp.startLine && cursorLine <= sp.endLine),
	);
	if (stateMatches.length === 1) {
		return { scope: 'SEGMENT', segmentId: stateMatches[0].id };
	}
	if (stateMatches.length > 1) {
		const prior = stateMatches.find((s) => s.id === previousSegmentId || s.fieldName === previousSegmentId);
		return { scope: 'SEGMENT', segmentId: (prior ?? stateMatches[0]).id };
	}

	const helperMatches = segments.filter((seg) =>
		seg.relatedSpans.some(
			(sp) => sp.kind === 'HELPER_METHOD' && cursorLine >= sp.startLine && cursorLine <= sp.endLine,
		),
	);
	if (helperMatches.length === 1) {
		return { scope: 'SEGMENT', segmentId: helperMatches[0].id };
	}
	if (helperMatches.length > 1) {
		const prior = helperMatches.find((s) => s.id === previousSegmentId || s.fieldName === previousSegmentId);
		return { scope: 'SEGMENT', segmentId: (prior ?? helperMatches[0]).id };
	}

	return { scope: 'WHOLE_AUTO', segmentId: null };
}

/**
 * Retrieves the Git baseline Java source for `filePath` from `HEAD` (when modified in working tree)
 * or from the merge-base with `origin/main` / `main` for branch diff comparison.
 */
export function resolveGitBaselineSource(
	workspaceRoot: string,
	filePath: string,
	currentSource?: string,
): string | null {
	const relPath = path.relative(workspaceRoot, filePath).split(path.sep).join('/');
	const tryGitShow = (ref: string): string | null => {
		try {
			return execFileSync('git', ['show', `${ref}:${relPath}`], {
				cwd: workspaceRoot,
				encoding: 'utf8',
				stdio: ['ignore', 'pipe', 'ignore'],
			});
		} catch {
			return null;
		}
	};

	const headSource = tryGitShow('HEAD');
	if (headSource && currentSource && headSource.trim() !== currentSource.trim()) {
		return headSource;
	}

	for (const baseBranch of ['origin/main', 'main', 'HEAD~1']) {
		try {
			const mergeBase = execFileSync('git', ['merge-base', 'HEAD', baseBranch], {
				cwd: workspaceRoot,
				encoding: 'utf8',
				stdio: ['ignore', 'pipe', 'ignore'],
			}).trim();
			if (mergeBase) {
				const baseSource = tryGitShow(mergeBase);
				if (baseSource) return baseSource;
			}
		} catch {
			// try next ref
		}
	}

	return headSource;
}

/** One Problems panel entry: a planned clip on the line of the point it comes before. */
export interface ClipProblem {
	/** 1-based */
	line: number;
	message: string;
	clipId: string;
}

/**
 * Problems panel entries for the planned clips in `clipsBySegment`. Simulated hits are left out: the
 * path is clear, so there is nothing to fix in the code. A clip without a line goes on its segment's
 * declaration.
 */
export function clipProblems(
	clipsBySegment: ReadonlyMap<string, readonly ClipEntry[]>,
	segments: readonly SegmentDescriptor[],
	alliance: 'Blue' | 'Red',
	robotConfigId: string,
): ClipProblem[] {
	const problems: ClipProblem[] = [];
	for (const clips of clipsBySegment.values()) {
		for (const clip of clips) {
			if (clip.kind !== 'PLANNED') continue;
			const line = clip.line ?? segments.find((s) => s.id === clip.segmentId)?.declarationStartLine ?? 1;
			problems.push({
				line: Math.max(1, line),
				clipId: clip.id,
				message: `${clip.label} at (${clip.firstContact.x.toFixed(2)}, ${clip.firstContact.y.toFixed(2)}), ${Math.round(clip.depthMeters * 100)} cm deep (${alliance}, ${robotConfigId} preview)`,
			});
		}
	}
	return problems.sort((a, b) => a.line - b.line);
}

/**
 * Keeps clips per segment across previews: a whole-auto result replaces them all, a segment result
 * only its own segment.
 */
export function mergeClips(
	previous: ReadonlyMap<string, readonly ClipEntry[]>,
	result: {
		scope: string;
		activeSegmentId: string;
		segments: readonly SegmentDescriptor[];
		clips: readonly ClipEntry[];
	},
): Map<string, ClipEntry[]> {
	const next = new Map<string, ClipEntry[]>();
	if (result.scope === 'WHOLE_AUTO') {
		for (const seg of result.segments) next.set(seg.id, []);
	} else {
		for (const [id, clips] of previous) next.set(id, [...clips]);
		next.set(result.activeSegmentId, []);
	}
	for (const clip of result.clips) {
		if (!next.has(clip.segmentId)) next.set(clip.segmentId, []);
		next.get(clip.segmentId)!.push(clip);
	}
	return next;
}

/** Where `edit`'s new text ends once applied: 1-based line, 0-based column. */
export function editEnd(edit: AutofixEdit): { line: number; column: number } {
	const lines = edit.text.split('\n');
	return lines.length === 1
		? { line: edit.line, column: edit.column + edit.text.length }
		: { line: edit.line + lines.length - 1, column: lines[lines.length - 1].length };
}

/** The edit that puts back what `edit` replaced in `before`. */
export function inverseEdit(before: string, edit: AutofixEdit): AutofixEdit {
	const offset = (line: number, column: number): number => {
		let at = 0;
		for (let l = 1; l < line; l++) at = before.indexOf('\n', at) + 1;
		return at + column;
	};
	const end = editEnd(edit);
	return {
		line: edit.line,
		column: edit.column,
		endLine: end.line,
		endColumn: end.column,
		text: before.slice(offset(edit.line, edit.column), offset(edit.endLine, edit.endColumn)),
	};
}
