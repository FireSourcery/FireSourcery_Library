'use strict';

const MARKDOWN_LINK = /\[[^\]\n]+\]\(([^)\s#]+\.[A-Za-z0-9]+)(?:#([^)\s]*))?\)/g;
const SEE_LINK = /[@\\]see(\s+)([^\s[\]()#]+\.[A-Za-z0-9]+)(?:#([^\s,;)]*))?/g;
const SEE_COMMAND_LENGTH = '@see'.length;
const SCHEME = /^[A-Za-z][A-Za-z0-9+.-]*:/;
const FOLDER_RELATIVE = /^\.\.?\//;
const LINE_FRAGMENT = /^L?\d+$/;
const FENCE = /^\s*(```|~~~)/;
const HEADING = /^#{1,6}\s+(.*?)\s*#*\s*$/;

function decode(text) { try { return decodeURIComponent(text); } catch { return text; } }

function literalEnd(text, start)
{
    let i = start + 1;
    while ((i < text.length) && (text[i] !== text[start]) && (text[i] !== '\n')) { i += (text[i] === '\\') ? 2 : 1; }
    return i + 1;
}

/** @brief  The comments in C or C++ source, as [start, end) offsets; string and character literals are skipped. */
function commentSpans(text)
{
    const spans = [];
    let i = 0;
    while (i < text.length)
    {
        const opener = text.substr(i, 2);
        if ((opener === '//') || (opener === '/*'))
        {
            const close = (opener === '//') ? text.indexOf('\n', i) : text.indexOf('*/', i + 2);
            const end = (close < 0) ? text.length : close + ((opener === '/*') ? 2 : 0);
            spans.push([i, end]);
            i = end;
        }
        else if ((text[i] === '"') || (text[i] === '\'')) { i = literalEnd(text, i); }
        else { i++; }
    }
    return spans;
}

/** @brief  A Markdown link, [text](path#fragment): the link covers all of it. */
function markdownLink(match) { return { offset: match.index, length: match[0].length, path: match[1], fragment: match[2] }; }

/** @brief  A path after @see or \see: the link covers the path and its fragment, not the command. */
function seeLink(match)
{
    const offset = match.index + SEE_COMMAND_LENGTH + match[1].length;
    return { offset, length: match.index + match[0].length - offset, path: match[2], fragment: match[3] };
}

const FORMS = [[MARKDOWN_LINK, markdownLink], [SEE_LINK, seeLink]];

/** @brief  Links to relative file paths inside the comments, in either form: { start, end, path, fragment }, offsets into text. */
function commentLinks(text)
{
    return commentSpans(text).flatMap(([start, end]) =>
        FORMS.flatMap(([pattern, form]) => [...text.slice(start, end).matchAll(pattern)].map(form))
            .filter(({ path }) => !SCHEME.test(path))
            .map(({ offset, length, path, fragment }) => ({
                start: start + offset,
                end: start + offset + length,
                path: decode(path),
                fragment: decode(fragment ?? ''),
            })))
        .sort((a, b) => a.start - b.start);
}

/**
    @brief  Where a link's path is looked for, in order: { from: 'folder' | 'root', path }, the folder being the source file's and the root the repo's.
    @note   A leading / names the repo root, as on GitHub; ./ and ../ name the folder only. Any other path is tried from the folder, then from the root.
*/
function searchOrder(path)
{
    if (path.startsWith('/')) { return [{ from: 'root', path: path.slice(1) }]; }
    if (FOLDER_RELATIVE.test(path)) { return [{ from: 'folder', path }]; }
    return [{ from: 'folder', path }, { from: 'root', path }];
}

/** @brief  Whether a fragment names a line, L60 or 60, which the editor opens directly. */
function isLineFragment(fragment) { return LINE_FRAGMENT.test(fragment); }

/** @brief  The anchor GitHub gives a heading: lower case, punctuation dropped, each space a hyphen. */
function slug(heading) { return heading.trim().toLowerCase().replace(/[^\p{L}\p{N}\s_-]/gu, '').replace(/\s/g, '-'); }

/**
    @brief  The 0-based line of the heading the fragment names in a markdown text, -1 if none.
    @note   A repeated heading's anchors take -1, -2, as GitHub's do; headings inside fenced code are not headings.
*/
function headingLine(markdown, fragment)
{
    const anchor = fragment.toLowerCase();
    const seen = new Map();
    let fenced = false;
    const lines = markdown.split(/\r?\n/);
    for (let i = 0; i < lines.length; i++)
    {
        if (FENCE.test(lines[i])) { fenced = !fenced; continue; }
        const heading = fenced ? null : HEADING.exec(lines[i]);
        if (heading)
        {
            const base = slug(heading[1]);
            const count = seen.get(base) ?? 0;
            seen.set(base, count + 1);
            if (((count === 0) ? base : `${base}-${count}`) === anchor) { return i; }
        }
    }
    return -1;
}

module.exports = { commentSpans, commentLinks, searchOrder, isLineFragment, slug, headingLine };
