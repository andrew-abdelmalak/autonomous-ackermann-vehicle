"""Static integrity and policy checks for the GitHub Pages site in site/."""

from __future__ import annotations

import json
import re
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import parse_qs, urlsplit

REPO_ROOT = Path(__file__).resolve().parents[1]
SITE_DIR = REPO_ROOT / 'site'
INDEX_HTML = SITE_DIR / 'index.html'

ALLOWED_EXTERNAL_PREFIXES = ('https://github.com/andrew-abdelmalak/autonomous-ackermann-vehicle',)
ALLOWED_EXTERNAL_EXACT = {
    'https://github.com/andrew-abdelmalak',
    'https://github.com/daniel-boules',
    'https://github.com/davidlouiss',
    'https://github.com/Kiro579',
    'https://github.com/SamirYacoub',
}
CSS_URL_RE = re.compile(r"url\((['\"]?)([^)'\"]+)\1\)")


class _LinkCollector(HTMLParser):
    def __init__(self) -> None:
        super().__init__()
        self.refs: list[tuple[str, str]] = []
        self.replay_card_hidden = False

    def handle_starttag(self, tag: str, attrs: list[tuple[str, str | None]]) -> None:
        attr_map = dict(attrs)
        if attr_map.get('id') == 'replay-card' and 'hidden' in attr_map:
            self.replay_card_hidden = True
        for attr, value in attrs:
            if attr in {'href', 'src'} and value is not None:
                self.refs.append((attr, value.strip()))


def _parse_html(html: str) -> _LinkCollector:
    parser = _LinkCollector()
    parser.feed(html)
    return parser


def test_site_local_refs_exist() -> None:
    html = INDEX_HTML.read_text(encoding='utf-8')
    parsed_doc = _parse_html(html)
    assert parsed_doc.refs, 'Expected href/src references in site/index.html'
    assert parsed_doc.replay_card_hidden, 'Expected #replay-card to remain hidden'

    for attr, value in parsed_doc.refs:
        if (
            not value
            or value in {'./', '.'}
            or value.startswith(('#', 'data:', 'mailto:', 'http://', 'https://'))
        ):
            continue

        parsed = urlsplit(value)
        if parsed.path == 'pdfjs/web/viewer.html':
            file_args = parse_qs(parsed.query).get('file', [])
            assert len(file_args) == 1, f'Expected ?file= on PDF.js link: {value}'
            pdf_target = (SITE_DIR / 'pdfjs' / 'web' / file_args[0]).resolve()
            expected_docs_pdf = (REPO_ROOT / 'docs' / pdf_target.name).resolve()
            assert expected_docs_pdf.is_file(), (
                f'PDF target for {attr}={value!r} not found at {expected_docs_pdf}'
            )
            continue

        target = (SITE_DIR / parsed.path).resolve()
        assert target.is_file(), f'Missing local {attr} target: {value} -> {target}'

    css = (SITE_DIR / 'styles.css').read_text(encoding='utf-8')
    for _, css_url in CSS_URL_RE.findall(html + '\n' + css):
        if css_url.startswith(('data:', 'http://', 'https://', '#')):
            continue
        target = (SITE_DIR / urlsplit(css_url).path).resolve()
        assert target.is_file(), f'Missing local CSS url() target: {css_url} -> {target}'


def test_site_external_refs_restricted_to_repo() -> None:
    html = INDEX_HTML.read_text(encoding='utf-8')
    for attr, value in _parse_html(html).refs:
        if not value.startswith(('http://', 'https://')):
            continue
        assert value in ALLOWED_EXTERNAL_EXACT or any(
            value.startswith(prefix) for prefix in ALLOWED_EXTERNAL_PREFIXES
        ), f'Disallowed external {attr}: {value}'
        assert not (value.lower().endswith('.pdf') and '/blob/' in value), (
            f'PDF must be served via PDF.js viewer, not GitHub blob: {value}'
        )

    css = (SITE_DIR / 'styles.css').read_text(encoding='utf-8')
    for _, css_url in CSS_URL_RE.findall(html + '\n' + css):
        assert not css_url.startswith(('http://', 'https://')), (
            f'Disallowed external CSS url(): {css_url}'
        )


def test_site_no_em_dash() -> None:
    for rel in ('site/index.html', 'site/styles.css', 'site/ask.js', 'site/search-index.json'):
        text = (REPO_ROOT / rel).read_text(encoding='utf-8')
        assert '\u2014' not in text, f'Found em dash (U+2014) in {rel}'


def test_ask_the_paper_assets_and_markup() -> None:
    html = INDEX_HTML.read_text(encoding='utf-8')
    for needle in (
        'href="#ask"',
        'id="ask"',
        'id="ask-form"',
        'id="ask-input"',
        'id="ask-status"',
        'id="ask-results"',
        'src="ask.js"',
    ):
        assert needle in html, f'Missing {needle!r} in site/index.html'

    ask_js = (SITE_DIR / 'ask.js').read_text(encoding='utf-8')
    assert 'cdn.jsdelivr.net' not in ask_js
    assert 'unpkg.com' not in ask_js
    assert './vendor/transformers/transformers.min.js' in ask_js
    assert 'pdfjs/web/viewer.html?file=../../docs/' in ask_js

    index = json.loads((SITE_DIR / 'search-index.json').read_text(encoding='utf-8'))
    assert index['model'] == 'Xenova/all-MiniLM-L6-v2'
    assert index['dtype'] == 'q8'
    assert len(index['passages']) > 0

    vendor = json.loads((REPO_ROOT / 'scripts' / 'vendor.json').read_text(encoding='utf-8'))
    paths = {entry['path'] for entry in vendor['files']}
    assert {
        'transformers/transformers.min.js',
        'ort/ort-wasm-simd-threaded.asyncify.mjs',
        'ort/ort-wasm-simd-threaded.asyncify.wasm',
    } <= paths
    for entry in vendor['files']:
        assert re.fullmatch(r'[0-9a-f]{64}', entry['sha256']), f'Bad sha256 for {entry["path"]}'

    pages_yml = (REPO_ROOT / '.github' / 'workflows' / 'pages.yml').read_text(encoding='utf-8')
    assert 'python3 scripts/fetch_vendor.py _site/vendor' in pages_yml
    assert 'cp docs/*.pdf _site/docs/' in pages_yml
    assert 'PDFJS_SHA256:' in pages_yml
