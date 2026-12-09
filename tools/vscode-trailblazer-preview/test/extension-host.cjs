const test = require('node:test');
const assert = require('node:assert/strict');
const Module = require('node:module');
const path = require('node:path');

void test('extension host gates on workspace trust, opens split pane with ViewColumn.Beside and preserveFocus, and cleans up on deactivate', async () => {
	const commands = new Map();
	const trustListeners = [];
	const createdPanels = [];
	let trusted = false;

	const repoRoot = path.resolve(__dirname, '../../..');
	const rightTrenchPath = path.join(repoRoot, 'comp-bot/src/main/java/frc/robot/autos/RightTrenchAuto.java');

	const mockVscode = {
		ViewColumn: { One: 1, Beside: -2 },
		TextEditorRevealType: { InCenterIfOutsideViewport: 2 },
		Uri: {
			file: (p) => ({ scheme: 'file', fsPath: p, toString: () => `file://${p}` }),
			joinPath: (base, ...segments) => ({
				scheme: 'file',
				fsPath: path.join(base.fsPath, ...segments),
				toString: () => `file://${path.join(base.fsPath, ...segments)}`,
			}),
		},
		Position: class {
			constructor(line, character) {
				this.line = line;
				this.character = character;
			}
		},
		Selection: class {
			constructor(anchor, active) {
				this.anchor = anchor;
				this.active = active;
			}
		},
		Range: class {
			constructor(start, end) {
				this.start = start;
				this.end = end;
			}
		},
		workspace: {
			get isTrusted() {
				return trusted;
			},
			workspaceFolders: [{ uri: { fsPath: repoRoot } }],
			getConfiguration: () => ({
				get: (_key, fallback) => fallback,
			}),
			onDidGrantWorkspaceTrust: (cb) => {
				trustListeners.push(cb);
				return { dispose() {} };
			},
			onDidChangeTextDocument: () => ({ dispose() {} }),
			onDidSaveTextDocument: () => ({ dispose() {} }),
			createFileSystemWatcher: () => ({
				onDidChange: () => ({ dispose() {} }),
				onDidCreate: () => ({ dispose() {} }),
				onDidDelete: () => ({ dispose() {} }),
				dispose() {},
			}),
			openTextDocument: async (p) => ({ lineCount: 200, uri: { fsPath: p } }),
		},
		window: {
			activeTextEditor: {
				document: {
					uri: { scheme: 'file', fsPath: rightTrenchPath },
					getText: () =>
						'package frc.robot.autos;\npublic final class RightTrenchAuto extends TrailblazerAuto<RightTrenchAuto.State> {\nstatic final AutoSegment CYCLE_1_SEGMENT = Trailblazer.segment("c1").stopAt(1,1,0).build();\n}',
				},
				selection: { active: { line: 2 } },
			},
			onDidChangeActiveTextEditor: () => ({ dispose() {} }),
			onDidChangeTextEditorSelection: () => ({ dispose() {} }),
			showErrorMessage: () => {},
			showTextDocument: async () => ({
				selection: null,
				revealRange() {},
			}),
			createWebviewPanel: (viewType, title, showOptions, options) => {
				const panel = {
					viewType,
					title,
					showOptions,
					options,
					disposed: false,
					webview: {
						cspSource: 'https://vscode-resource.test',
						html: '',
						asWebviewUri: (u) => u,
						postMessage: async () => true,
						onDidReceiveMessage: () => ({ dispose() {} }),
					},
					reveal() {},
					onDidDispose: (cb) => {
						panel._onDispose = cb;
						return { dispose() {} };
					},
					dispose() {
						this.disposed = true;
						if (this._onDispose) this._onDispose();
					},
				};
				createdPanels.push(panel);
				return panel;
			},
		},
		commands: {
			registerCommand: (name, cb) => {
				commands.set(name, cb);
				return { dispose() {} };
			},
		},
	};

	const origLoad = Module._load;
	Module._load = function (request, parent, isMain) {
		if (request === 'vscode') return mockVscode;
		return origLoad.call(this, request, parent, isMain);
	};

	try {
		const extPath = path.resolve(__dirname, '..');
		const ext = require('../out/extension.cjs');
		const context = {
			extensionPath: extPath,
			extensionUri: { fsPath: extPath },
			subscriptions: [],
		};

		// 1. Activate in untrusted workspace -> no panel created
		trusted = false;
		ext.activate(context);
		assert.equal(createdPanels.length, 0);

		// Running command while untrusted remains blocked
		await commands.get('trailblazer.previewAuto')();
		assert.equal(createdPanels.length, 0);

		// 2. Grant workspace trust -> opens panel beside active editor with preserveFocus: true
		trusted = true;
		for (const listener of trustListeners) listener();
		assert.equal(createdPanels.length, 1);
		assert.equal(createdPanels[0].showOptions.viewColumn, mockVscode.ViewColumn.Beside);
		assert.equal(createdPanels[0].showOptions.preserveFocus, true);
		assert.match(createdPanels[0].webview.html, /Field2d_2026FRCFieldV2\/image\.png/);

		// 3. Deactivate disposes active panels and workers cleanly
		ext.deactivate();
		assert.equal(createdPanels[0].disposed, true);
	} finally {
		Module._load = origLoad;
	}
});

void test('extension host applies a checked autofix as one edit, highlights it, and undoes exactly that edit', async () => {
	const repoRoot = path.resolve(__dirname, '../../..');
	const autoPath = path.join(repoRoot, 'comp-bot/src/main/java/frc/robot/autos/RightTrenchAuto.java');
	const original =
		'package frc.robot.autos;\npublic final class RightTrenchAuto extends TrailblazerAuto<RightTrenchAuto.State> {\nstatic final AutoSegment CYCLE_1_SEGMENT = Trailblazer.segment("c1").stopAt(END).build();\n}';
	const doc = {
		text: original,
		version: 1,
		lineCount: 4,
		uri: { scheme: 'file', fsPath: autoPath, toString: () => `file://${autoPath}` },
		getText() {
			return this.text;
		},
	};
	const offset = (pos) => {
		let at = 0;
		for (let l = 0; l < pos.line; l++) at = doc.text.indexOf('\n', at) + 1;
		return at + pos.character;
	};
	const applied = [];
	const decorations = [];
	const posted = [];
	const infoMessages = [];
	let onMessage;
	const mockVscode = {
		ViewColumn: { One: 1, Beside: -2 },
		TextEditorRevealType: { InCenterIfOutsideViewport: 2 },
		OverviewRulerLane: { Right: 4 },
		ThemeColor: class {
			constructor(id) {
				this.id = id;
			}
		},
		Uri: {
			file: (p) => ({ scheme: 'file', fsPath: p, toString: () => `file://${p}` }),
			joinPath: (base, ...segments) => ({ scheme: 'file', fsPath: path.join(base.fsPath, ...segments) }),
		},
		Position: class {
			constructor(line, character) {
				this.line = line;
				this.character = character;
			}
		},
		Selection: class {},
		Range: class {
			constructor(start, end) {
				this.start = start;
				this.end = end;
			}
		},
		WorkspaceEdit: class {
			constructor() {
				this.edits = [];
			}
			replace(uri, range, text) {
				this.edits.push({ uri, range, text });
			}
		},
		workspace: {
			isTrusted: false,
			workspaceFolders: [],
			getConfiguration: () => ({ get: (_key, fallback) => fallback }),
			onDidGrantWorkspaceTrust: () => ({ dispose() {} }),
			onDidChangeTextDocument: () => ({ dispose() {} }),
			onDidSaveTextDocument: () => ({ dispose() {} }),
			createFileSystemWatcher: () => ({
				onDidChange: () => ({ dispose() {} }),
				onDidCreate: () => ({ dispose() {} }),
				onDidDelete: () => ({ dispose() {} }),
				dispose() {},
			}),
			openTextDocument: async () => doc,
			applyEdit: async (edit) => {
				for (const e of edit.edits) {
					doc.text = doc.text.slice(0, offset(e.range.start)) + e.text + doc.text.slice(offset(e.range.end));
					doc.version++;
					applied.push(e);
				}
				return true;
			},
		},
		window: {
			activeTextEditor: {
				document: { uri: doc.uri, getText: () => doc.text },
				selection: { active: { line: 2 } },
			},
			visibleTextEditors: [{ document: doc, setDecorations: (_type, ranges) => decorations.push(ranges) }],
			createTextEditorDecorationType: () => ({ dispose() {} }),
			onDidChangeActiveTextEditor: () => ({ dispose() {} }),
			onDidChangeTextEditorSelection: () => ({ dispose() {} }),
			onDidChangeVisibleTextEditors: () => ({ dispose() {} }),
			showErrorMessage: () => {},
			showWarningMessage: () => {},
			showInformationMessage: (...args) => {
				infoMessages.push(args);
				return Promise.resolve(undefined);
			},
			showTextDocument: async () => ({ revealRange() {} }),
			createWebviewPanel: () => {
				const panel = {
					title: '',
					webview: {
						cspSource: 'x',
						html: '',
						asWebviewUri: (u) => u,
						postMessage: async (m) => {
							posted.push(m);
							return true;
						},
						onDidReceiveMessage: (cb) => {
							onMessage = cb;
							return { dispose() {} };
						},
					},
					reveal() {},
					onDidDispose: () => ({ dispose() {} }),
					dispose() {},
				};
				return panel;
			},
		},
		languages: {
			createDiagnosticCollection: () => ({ set() {}, clear() {}, dispose() {} }),
		},
		commands: { registerCommand: (_name, cb) => ({ dispose() {}, cb }) },
	};

	const origLoad = Module._load;
	Module._load = function (request, parent, isMain) {
		if (request === 'vscode') return mockVscode;
		return origLoad.call(this, request, parent, isMain);
	};
	try {
		delete require.cache[require.resolve('../out/extension.cjs')];
		const ext = require('../out/extension.cjs');
		const extPath = path.resolve(__dirname, '..');
		const subscriptions = [];
		ext.activate({ extensionPath: extPath, extensionUri: { fsPath: extPath }, subscriptions });
		// Open the preview without starting a worker: trust only for the open call
		mockVscode.workspace.isTrusted = true;
		const previewCommand = subscriptions.find((s) => typeof s.cb === 'function');
		await previewCommand.cb();
		assert.ok(onMessage, 'Expected the preview panel to open');

		const candidate = {
			id: 'fix-0',
			kind: 'FINISH_TURN_EARLIER',
			title: 'Finish the turn 1.0 m sooner',
			code: '.reachHeadingBefore(1.0)',
			edit: { line: 3, column: 80, endLine: 3, endColumn: 80, text: '.reachHeadingBefore(1.0)' },
			applicable: true,
			reason: null,
			deltaSeconds: 0.06,
			note: null,
			path: [],
			robot: null,
		};
		assert.equal(original.split('\n')[2].slice(68, 80), '.stopAt(END)');
		// A fix checked against an older revision is refused
		onMessage({ type: 'applyAutofix', candidate, sourceRevision: 7 });
		await new Promise((r) => setTimeout(r, 10));
		assert.equal(applied.length, 0);

		onMessage({ type: 'applyAutofix', candidate, sourceRevision: 0 });
		await new Promise((r) => setTimeout(r, 10));
		assert.equal(applied.length, 1);
		assert.match(doc.text, /\.stopAt\(END\)\.reachHeadingBefore\(1\.0\)\.build\(\)/);
		assert.equal(infoMessages.at(-1)[1], 'Undo');
		assert.ok(posted.some((m) => m.type === 'autofixState' && m.title === candidate.title));
		const highlight = decorations.at(-1)[0];
		assert.deepEqual([highlight.start.line, highlight.start.character, highlight.end.character], [2, 80, 104]);

		onMessage({ type: 'undoAutofix' });
		await new Promise((r) => setTimeout(r, 10));
		assert.equal(doc.text, original);
		assert.equal(posted.at(-1).type, 'autofixState');
		assert.equal(posted.at(-1).title, null);
		assert.deepEqual(decorations.at(-1), []);
		ext.deactivate();
	} finally {
		Module._load = origLoad;
	}
});
