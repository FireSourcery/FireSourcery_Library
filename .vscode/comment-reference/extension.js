'use strict';

const vscode = require('vscode');
const { commentLinks, searchOrder, isLineFragment, headingLine } = require('./links');

function exists(uri) { return vscode.workspace.fs.stat(uri).then(() => true, () => false); }

/** @brief  The repo root above a folder: the nearest folder holding .git, a folder or a worktree's file; else the workspace folder, else the folder itself. */
async function repoRoot(folder)
{
    for (let dir = folder; ; dir = vscode.Uri.joinPath(dir, '..'))
    {
        if (await exists(vscode.Uri.joinPath(dir, '.git'))) { return dir; }
        if (vscode.Uri.joinPath(dir, '..').path === dir.path) { return vscode.workspace.getWorkspaceFolder(folder)?.uri ?? folder; }
    }
}

/** @brief  The first file of the link's search order that exists; the first candidate if none does. */
async function locate(folder, path)
{
    let first = null;
    for (const { from, path: relative } of searchOrder(path))
    {
        const uri = vscode.Uri.joinPath((from === 'root') ? await repoRoot(folder) : folder, relative);
        first ??= uri;
        if (await exists(uri)) { return uri; }
    }
    return first;
}

/** @brief  The fragment the editor opens at: a line fragment as written, a heading as its line, none if the heading is not found. */
async function lineFragment(uri, fragment)
{
    if ((fragment === '') || isLineFragment(fragment)) { return fragment; }
    const line = await vscode.workspace.fs.readFile(uri).then((bytes) => headingLine(new TextDecoder().decode(bytes), fragment), () => -1);
    return (line < 0) ? '' : `L${line + 1}`;
}

/**
    @brief  Makes [text](path.md#heading) and @see path.md#heading in C and C++ comments a link.
    @note   The path and heading are resolved on click, so files are read only when a link is followed.
*/
class CommentLinkProvider
{
    provideDocumentLinks(document)
    {
        const folder = vscode.Uri.joinPath(document.uri, '..');
        return commentLinks(document.getText()).map(({ start, end, path, fragment }) =>
            Object.assign(new vscode.DocumentLink(new vscode.Range(document.positionAt(start), document.positionAt(end))), { folder, path, fragment }));
    }

    async resolveDocumentLink(link)
    {
        const uri = await locate(link.folder, link.path);
        link.target = uri.with({ fragment: await lineFragment(uri, link.fragment) });
        return link;
    }
}

function activate(context)
{
    context.subscriptions.push(vscode.languages.registerDocumentLinkProvider([{ language: 'c' }, { language: 'cpp' }], new CommentLinkProvider()));
}

function deactivate() {}

module.exports = { activate, deactivate };
