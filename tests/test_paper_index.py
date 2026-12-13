"""The paper's search passages come from its LaTeX source; the committed index must match."""

from __future__ import annotations

import json
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO / 'scripts'))
import paper_latex  # noqa: E402


def test_paper_passages_match_the_latex() -> None:
    """A stale index fails: rebuild with scripts/build_search_index.py after editing the paper."""
    index = json.loads((REPO / 'site' / 'search-index.json').read_text(encoding='utf-8'))
    stored = [(p['section'], p['text']) for p in index['passages']]
    assert stored == [(p['section'], p['text']) for p in paper_latex.passages()]


def test_every_section_is_labelled_like_the_pdf() -> None:
    sections = {p['section'] for p in paper_latex.passages()}
    assert {
        'Abstract',
        'I. Introduction',
        'II. Related Work',
        'III. Integrated System Architecture',
        'IV-A. Vehicle Platform',
        'IV-C. Track Scenarios and Final Parameters',
        'V-A. Longitudinal and Lateral Control',
        'V-B. Track Planner',
        'V-C. Kalman-Filter Localization',
        'VI-B. Straight-Track State Tracking Under Injected Noise',
        'VI-C. Racing-Track Path Following and Localization',
        'VII. Discussion and Limitations',
        'VIII. Conclusion',
    } <= sections


def test_index_excludes_authors_affiliations_emails_and_references() -> None:
    index = json.loads((REPO / 'site' / 'search-index.json').read_text(encoding='utf-8'))
    joined = ' '.join(p['text'] for p in index['passages'])
    forbidden_items = (
        'Andrew Abdelmalak',
        'Daniel Boules',
        'David Girgis',
        'Kirolous Kirolous',
        'Samir Yacoub',
        'Youssef Salama',
        'German University in Cairo',
        'student.guc.edu.eg',
        '@',
        'Hoffmann',
        'Georgiev',
        'Peiris',
    )
    for forbidden in forbidden_items:
        assert forbidden not in joined, f'Unexpected excluded text in index: {forbidden!r}'
