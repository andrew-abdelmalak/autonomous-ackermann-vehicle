"""Quality of "Ask the paper": the top three passages must hold the answer on the right page."""

from __future__ import annotations

import json
import re
import sys
from pathlib import Path

import pytest

REPO = Path(__file__).resolve().parents[1]

pytest.importorskip('onnxruntime')
sys.path.insert(0, str(REPO / 'scripts'))
from build_search_index import Embedder, embed_text, load_vectors, rank  # noqa: E402

# (question, PDF pages that answer it, regex the answering passage must match)
QUESTIONS: list[tuple[str, set[int], str]] = [
    (
        'What ROS 2 distribution and Gazebo version does the stack use?',
        {1, 2, 5},
        r'ROS 2 Jazzy.*Gazebo Harmonic',
    ),
    (
        'What measurement noise standard deviations were injected in simulation?',
        {1, 2},
        r'0\.03.*0\.04.*0\.05.*0\.08',
    ),
    (
        'What is the straight-track position RMSE before and after Kalman filtering?',
        {1, 4},
        r'4\.17\s?cm.*0\.71\s?cm',
    ),
    (
        'What is the racing-track position RMSE after Kalman filtering?',
        {1, 4},
        r'0\.69\s?cm',
    ),
    (
        'How much did heading RMSE drop on the straight and racing tracks?',
        {1, 4},
        r'2\.19°.*0\.42°',
    ),
    (
        'What host computer and microcontroller are used on the physical vehicle?',
        {1, 2, 4},
        r'Raspberry Pi 4.*Pico|Pi 4.*RP2040',
    ),
    (
        'What motor driver, steering servo, and IMU does the Pico control?',
        {2},
        r'L298N.*MG995.*MPU-6050',
    ),
    (
        'What USB serial baud rate and timeout failsafe connect the Pi and Pico?',
        {2},
        r'115200\s+baud.*2000\s?ms',
    ),
    (
        'What is the encoder resolution on the Arduino Uno versus the Pico?',
        {2},
        r'3,663\s+ticks/m.*7,000\s+ticks/m',
    ),
    (
        'What wheelbase and control loop frequency does the final stack use?',
        {2},
        r'0\.255\s?m.*50\s?Hz|Wheelbase\): 0\.255 m.*50 Hz',
    ),
    (
        'What are the PID gains and slew-rate limit of the longitudinal speed controller?',
        {2},
        r'0\.85, 0\.10, 0\.03|0\.30\s?m/s²',
    ),
    (
        'Why is the lateral controller called Stanley-style rather than pure Stanley?',
        {2, 3},
        r'heading error.*cross-track.*integral bias.*yaw-rate damping',
    ),
    (
        (
            'What speeds does the planner schedule on the racing track '
            'during straights and lane changes?'
        ),
        {2, 3, 4, 5},
        r'0\.26\s?m/s.*0\.14\s?m/s|0\.14\s?m/s.*0\.26\s?m/s|0\.26 / 0\.14 m/s',
    ),
    (
        'What five states are in the Kalman filter state vector?',
        {3},
        r'\[x, y, θ, v, ω\]',
    ),
    (
        'What is the filtered lateral deviation on the straight and racing tracks?',
        {4},
        r'0\.0034\s?m|0\.0026\s?m',
    ),
    (
        'Why can real-world hardware RMSE not be reported from the available artifacts?',
        {4, 5},
        r'synchronized hardware.*ground truth|synchronized hardware logs',
    ),
]
MIN_HIT_RATE = 0.75


@pytest.fixture(scope='module')
def setup():
    index = json.loads((REPO / 'site' / 'search-index.json').read_text(encoding='utf-8'))
    return index, load_vectors(index), Embedder()


def test_index_shape(setup) -> None:
    index, vectors, _ = setup
    assert vectors.shape == (len(index['passages']), 384)
    assert {p['doc'] for p in index['passages']} == {'autonomous_ackermann_vehicle_paper.pdf'}


def test_index_matches_the_model(setup) -> None:
    """A stale or hand-edited index fails: stored vectors must match fresh embeddings."""
    index, vectors, embed = setup
    for i in (0, len(index['passages']) // 2, len(index['passages']) - 1):
        p = index['passages'][i]
        fresh = embed([embed_text(p)])[0]
        assert float(fresh @ vectors[i]) > 0.97, p['section']


def test_hit_at_3(setup) -> None:
    index, vectors, embed = setup
    items = index['passages']
    queries = embed([q for q, _, _ in QUESTIONS])
    misses = []
    for (question, pages, needle), query in zip(QUESTIONS, queries, strict=True):
        top = [items[i] for i in rank(question, query, items, vectors)[:3]]
        hit = any(p['page'] in pages and re.search(needle, p['text'], re.IGNORECASE) for p in top)
        if not hit:
            misses.append(question)
    rate = 1 - len(misses) / len(QUESTIONS)
    hits = len(QUESTIONS) - len(misses)
    print(f'hit@3 = {rate:.3f} ({hits}/{len(QUESTIONS)}); missed: {misses}')
    assert rate >= MIN_HIT_RATE, misses
