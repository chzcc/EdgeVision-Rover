"""Offline cosine reranking and a masked RGB color baseline."""

import math
from collections import Counter
from colorsys import rgb_to_hsv
from dataclasses import dataclass

from .types import QueryResponse, QueryStatus


@dataclass(frozen=True)
class RerankEntry:
    instance_id: str
    clip_cosine: float


@dataclass(frozen=True)
class RerankResult:
    status: QueryStatus
    ranked_ids: list[str]
    scores: dict[str, float]
    margin: float | None
    needs_clarification: bool
    reason: str


def _unit_vector(vector: tuple[float, ...]) -> tuple[float, ...]:
    if any(type(value) not in (int, float) or not -math.inf < value < math.inf for value in vector):
        raise ValueError("embedding components must be finite numbers")
    scale = max(map(abs, vector))
    if scale == 0:
        raise ValueError("embedding norm must be nonzero")
    # Scale first to keep the norm representable for very large or small components.
    scaled = tuple(value / scale for value in vector)
    norm = math.hypot(*scaled)
    return tuple(value / norm for value in scaled)


def cosine_similarity(vec_a: tuple[float, ...], vec_b: tuple[float, ...]) -> float:
    if not vec_a or len(vec_a) != len(vec_b):
        raise ValueError("embeddings must have the same nonzero dimension")
    cosine = math.fsum(a * b for a, b in zip(_unit_vector(vec_a), _unit_vector(vec_b)))
    return max(-1.0, min(1.0, cosine))


def rerank_query_candidates(
    response: QueryResponse,
    text_embedding: tuple[float, ...],
    instance_embeddings: dict[str, tuple[float, ...]],
    *,
    min_margin: float = 0.05,
) -> RerankResult:
    if type(min_margin) not in (int, float) or not 0 <= min_margin < math.inf:
        raise ValueError("min_margin must be finite and nonnegative")
    if response.status in (QueryStatus.UNKNOWN, QueryStatus.STALE_MAP):
        return RerankResult(response.status, [], {}, None, False, response.status.value)

    entries = []
    missing = []
    for instance_id in response.candidate_ids:
        if instance_id in instance_embeddings:
            score = cosine_similarity(text_embedding, instance_embeddings[instance_id])
            entries.append(RerankEntry(instance_id, score))
        else:
            missing.append(instance_id)

    entries.sort(key=lambda entry: (-entry.clip_cosine, entry.instance_id))
    missing.sort()
    scores = {entry.instance_id: entry.clip_cosine for entry in entries}
    ranked_ids = [*scores, *missing]

    margin = None
    needs_clarification = False
    reason = "Ranked by CLIP cosine similarity"
    if response.status == QueryStatus.AMBIGUOUS:
        if len(entries) >= 2:
            margin = entries[0].clip_cosine - entries[1].clip_cosine
        needs_clarification = bool(missing) or margin is None or margin < min_margin
        if margin is None:
            reason = "Fewer than two scored candidates"
        elif margin < min_margin:
            reason = "Cosine margin below threshold"
    if missing:
        missing_reason = f"Missing embeddings for {', '.join(missing)}"
        reason = f"{missing_reason}. {reason}" if entries else missing_reason
    return RerankResult(response.status, ranked_ids, scores, margin, needs_clarification, reason)


_COLOR_ORDER = ("红色", "蓝色", "绿色", "黄色", "黑色", "白色", "灰色")


def _pixel_color(red: int, green: int, blue: int) -> str:
    hue, saturation, value = rgb_to_hsv(red / 255, green / 255, blue / 255)
    if value <= 0.2:
        return "黑色"
    if saturation <= 0.2:
        return "白色" if value >= 0.8 else "灰色"
    degrees = hue * 360
    if degrees < 30 or degrees >= 330:
        return "红色"
    if degrees < 90:
        return "黄色"
    if degrees < 180:
        return "绿色"
    return "蓝色"


def estimate_dominant_color_hsv(rgb_pixels: list[tuple[int, int, int]]) -> str | None:
    """Return the most frequent palette color, breaking ties in palette order."""
    if not rgb_pixels:
        return None
    votes = Counter()
    for pixel in rgb_pixels:
        if (not isinstance(pixel, (tuple, list)) or len(pixel) != 3
                or any(type(value) is not int or not 0 <= value <= 255 for value in pixel)):
            raise ValueError("expected three integer RGB components in [0, 255]")
        votes[_pixel_color(*pixel)] += 1
    return max(_COLOR_ORDER, key=votes.__getitem__)
