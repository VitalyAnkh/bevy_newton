#!/usr/bin/env python3
"""Generate warm Studio Ghibli chapter illustrations for the bevy_newton book via Codex gpt-image-2.6."""

from __future__ import annotations

import argparse
import base64
from concurrent.futures import ThreadPoolExecutor, as_completed
import json
import os
import subprocess
import sys
import time
from pathlib import Path

try:
    import tomllib
except ModuleNotFoundError as exc:  # pragma: no cover - Python 3.11+ expected
    raise SystemExit("Python 3.11+ is required for tomllib") from exc


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_OUT_DIR = SCRIPT_DIR.parent / "assets" / "images"

STYLE_GUIDE = (
    "Warm, cozy, high-quality Studio Ghibli hand-painted anime illustration style, traditional Hayao Miyazaki "
    "watercolor and poster-color gouache textures on fine art paper, sunlit wooden craftsman physics workshop "
    "bathed in golden afternoon window light with soft floating sunlit dust motes, warm honey-oak and walnut "
    "wood grain, hand-carved wooden blocks, gleaming warm brass fittings and springs, luminous hand-blown "
    "glass marbles, gentle cel-shaded highlights, inviting tactile physical intuition, 2D/2.5D side-view "
    "composition. "
    "CRITICAL RULE: Strictly NO text, NO words, NO letters, NO numbers, NO digits, NO kanji, NO kana, "
    "NO chalk writing, NO labels, and NO watermarks anywhere in the image. Purely visual physical objects and motion."
)

ILLUSTRATIONS: dict[str, str] = {
    "hero-xpbd-engine.png": (
        "Sunlit cozy artisan physics workshop workbench showcase: colorful hand-blown glass marbles in "
        "sky-blue, honey-amber, and coral-red colliding and bouncing gracefully alongside tumbling hand-carved "
        "beechwood and brass-trimmed cubes across stepped wooden platforms, delicate hand-painted cream-white "
        "parabolic motion arcs and gentle golden impact sparkles at contact points, warm sunlit workshop "
        "window glow in the background. "
        + STYLE_GUIDE
    ),
    "ch01-elastic-balls.png": (
        "Close-up side view above a warm sunlit oak tabletop: two lustrous hand-blown glass spheres—one clear "
        "sky-blue and one warm honey-amber—colliding elastically right at center with a soft golden star-like "
        "contact flash, accompanied by delicate translucent hand-painted strobe ghost spheres and smooth "
        "cream-colored curved motion arcs tracing their incoming approach and outgoing rebound paths. "
        + STYLE_GUIDE
    ),
    "ch02-marble-pour.png": (
        "Charming wooden marble-run contraption on a sunlit craftsman workbench: a joyful stream of colorful "
        "translucent glass marbles in sky-blue, emerald, amber, and coral pouring from an upper carved wooden "
        "chute, bouncing down three staggered angled wooden shelves with delicate painted white bounce arcs "
        "and tiny golden clink sparks into a smooth carved walnut catch basin at the bottom. "
        + STYLE_GUIDE
    ),
    "ch03-tower-stacking.png": (
        "Side-by-side visual comparison on a sunlit wooden workbench separated by a subtle beam of window light: "
        "on the left half, a crooked unstable tower of eight carved wooden blocks buckling and toppling over "
        "mid-collapse with blocks tumbling onto the oak surface and soft motion streaks; on the right half, "
        "an identical tall eight-block carved wooden tower standing peacefully straight, balanced, and rock-solid "
        "in warm sunlight with delicate concentric golden-cream harmony rings around its base. "
        + STYLE_GUIDE
    ),
    "ch04-dynamic-boxes.png": (
        "Lively mid-air tabletop collision scene: hand-carved wooden crates with warm brass corner brackets and "
        "luminous sky-blue glass spheres tumbling and colliding mid-air above angled wooden ramps, crisp "
        "hand-painted golden-coral contact sparks and tiny directional breeze lines right at colliding box "
        "corners and edges, cozy sunlit workshop atmosphere. "
        + STYLE_GUIDE
    ),
    "ch05-spinning-bodies.png": (
        "Expressive off-center impact in clean 2D side view above a sunlit wooden workbench: a fast sky-blue "
        "glass marble with a hand-painted white motion streak striking the upper-right corner of a suspended "
        "carved walnut rectangular block, sending the wooden block spinning counter-clockwise with sweeping "
        "hand-painted cream-and-amber curved rotational ribbons orbiting around a gleaming round brass pin "
        "embedded at its exact center of mass. "
        + STYLE_GUIDE
    ),
    "ch06-debug-inspector.png": (
        "Whimsical physics inventor observation table: carved wooden blocks and glass spheres frozen mid-collision "
        "over warm cream drafting paper, overlaid with delicate glowing emerald-green geometric outline frames "
        "and center crosshairs, sky-blue painted directional velocity arrows, coral-pink perpendicular contact "
        "normal arrows at touch points, and a charming brass-and-walnut mechanical timeline slider bar at the "
        "bottom featuring only pure geometric play-triangle and pause-bars brass shapes with zero text or numbers. "
        + STYLE_GUIDE
    ),
    "ch07-coulomb-friction.png": (
        "Three parallel inclined wooden ramps placed side-by-side at identical angles on a sunlit workshop bench, "
        "each carrying a carved honey-wood block: the left ramp is topped with smooth glistening pale-blue ice "
        "where the block slides rapidly near the bottom leaving long white motion streaks; the middle ramp is "
        "topped with satin brushed brass where the block slides slowly halfway down with short gentle streaks; "
        "the right ramp is topped with dark textured cork-and-rubber grip where the block rests completely still "
        "near the top in warm golden sunlight. "
        + STYLE_GUIDE
    ),
    "ch08-avian-evolution.png": (
        "Intricate miniature suspension bridge and coupled brass pendulum contraption spanning between two "
        "carved wooden pillars on a sunlit craftsman workbench: linked wooden bridge planks, gleaming brass "
        "pivot joints, and coiled brass springs cradling a rolling sky-blue glass sphere, while a delicate "
        "faintly glowing square lattice grid shimmers softly in the sunlit air around the active moving bodies. "
        + STYLE_GUIDE
    ),
}


def load_config() -> tuple[str, str]:
    home = Path.home()
    config_path = home / ".codex" / "config.toml"
    auth_path = home / ".codex" / "auth.json"

    if not config_path.exists():
        raise RuntimeError(f"Codex config not found at {config_path}")

    with config_path.open("rb") as fh:
        config = tomllib.load(fh)

    provider_name = config["model_provider"]
    provider = config["model_providers"][provider_name]
    base_url = provider["base_url"].rstrip("/")

    api_key = os.environ.get("OPENAI_API_KEY") or provider.get("experimental_bearer_token")
    if not api_key and auth_path.exists():
        with auth_path.open("r", encoding="utf-8") as fh:
            auth = json.load(fh)
        api_key = auth.get("OPENAI_API_KEY")

    if not api_key:
        raise RuntimeError(
            "API key not found in OPENAI_API_KEY, ~/.codex/config.toml experimental_bearer_token, "
            "or ~/.codex/auth.json"
        )

    return base_url, api_key


def images_endpoint(base_url: str) -> str:
    if base_url.endswith("/v1"):
        return f"{base_url}/images/generations"
    return f"{base_url}/v1/images/generations"


def generate_image(
    endpoint: str,
    api_key: str,
    prompt: str,
    model: str,
    size: str,
    quality: str,
    timeout: int,
) -> dict:
    payload: dict[str, object] = {
        "model": model,
        "prompt": prompt,
        "size": size,
    }
    if quality and quality != "omit":
        payload["quality"] = quality

    body = json.dumps(payload)
    user_agent = (
        "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 "
        "(KHTML, like Gecko) Chrome/125.0.0.0 Safari/537.36"
    )
    result = subprocess.run(
        [
            "curl",
            "--silent",
            "--show-error",
            "-i",
            "--max-time",
            str(timeout),
            "-A",
            user_agent,
            "-H",
            f"Authorization: Bearer {api_key}",
            "-H",
            "Content-Type: application/json",
            "-d",
            body,
            endpoint,
        ],
        check=False,
        capture_output=True,
        text=True,
    )
    if result.returncode != 0:
        raise RuntimeError(
            f"curl exited {result.returncode} for {endpoint}: "
            f"{result.stderr.strip() or result.stdout[:400].strip()}"
        )

    raw = result.stdout
    parts = raw.split("\r\n\r\n")
    if len(parts) < 2:
        parts = raw.split("\n\n")
    headers = parts[0]
    resp_body = parts[-1].strip()
    status_line = headers.splitlines()[0] if headers else ""
    if " 200 " not in status_line:
        raise RuntimeError(f"HTTP error ({status_line}): {resp_body[:600]}")

    return json.loads(resp_body)


def save_image(response_json: dict, output_path: Path, timeout: int = 120) -> int:
    data = response_json.get("data") or []
    if not data:
        raise RuntimeError(f"No data field in response: {str(response_json)[:400]}")

    item = data[0]
    b64_image = item.get("b64_json")
    if b64_image:
        image_bytes = base64.b64decode(b64_image)
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_bytes(image_bytes)
        return len(image_bytes)

    image_url = item.get("url")
    if image_url:
        dl = subprocess.run(
            ["curl", "--silent", "--show-error", "--fail", "-L", "--max-time", str(timeout), image_url],
            check=False,
            capture_output=True,
        )
        if dl.returncode != 0:
            raise RuntimeError(f"Failed downloading image URL {image_url}: {dl.stderr.decode(errors='replace')}")
        output_path.parent.mkdir(parents=True, exist_ok=True)
        output_path.write_bytes(dl.stdout)
        return len(dl.stdout)

    raise RuntimeError(f"Neither b64_json nor url in response item: {item}")


def generate_one(
    filename: str,
    prompt: str,
    out_dir: Path,
    endpoint: str,
    api_key: str,
    model: str,
    size: str,
    quality: str,
    timeout: int,
    retries: int = 4,
) -> tuple[str, Path, int, float]:
    t0 = time.monotonic()
    out_path = out_dir / filename
    last_err: Exception | None = None
    for attempt in range(1, retries + 2):
        try:
            resp = generate_image(
                endpoint=endpoint,
                api_key=api_key,
                prompt=prompt,
                model=model,
                size=size,
                quality=quality,
                timeout=timeout,
            )
            nbytes = save_image(resp, out_path, timeout=timeout)
            elapsed = time.monotonic() - t0
            return filename, out_path, nbytes, elapsed
        except Exception as exc:  # noqa: BLE001
            last_err = exc
            if attempt <= retries:
                print(
                    f"[retry {attempt}/{retries}] {filename} failed: {exc}",
                    file=sys.stderr,
                    flush=True,
                )
                time.sleep(2.5 * attempt)
    assert last_err is not None
    raise last_err


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", default="gpt-image-2.6", help="Image model ID (default: gpt-image-2.6)")
    parser.add_argument("--size", default="1536x1024", help="Image dimensions (e.g. 1536x1024 or 1024x1024)")
    parser.add_argument("--quality", default="high", help="Quality: high, medium, low, auto, or omit")
    parser.add_argument("--out-dir", type=Path, default=DEFAULT_OUT_DIR, help="Output directory for PNG files")
    parser.add_argument(
        "--only",
        nargs="+",
        help="Generate only specific filename(s), e.g. --only hero-xpbd-engine.png",
    )
    parser.add_argument("--prompt", help="Custom prompt override (use with --output)")
    parser.add_argument("--output", type=Path, help="Custom single output file path (use with --prompt)")
    parser.add_argument("--skip-existing", action="store_true", help="Skip files that already exist")
    parser.add_argument("--jobs", type=int, default=2, help="Parallel generation workers (default: 2)")
    parser.add_argument("--timeout", type=int, default=360, help="Per-request curl timeout in seconds")
    parser.add_argument("--retries", type=int, default=4, help="Retries per image on transient errors")
    parser.add_argument("--list", action="store_true", help="List configured target filenames and exit")
    args = parser.parse_args()

    if args.list:
        for name in ILLUSTRATIONS:
            print(name)
        return 0

    base_url, api_key = load_config()
    endpoint = images_endpoint(base_url)

    if args.prompt or args.output:
        if not (args.prompt and args.output):
            parser.error("--prompt and --output must be provided together")
        t0 = time.monotonic()
        resp = generate_image(
            endpoint=endpoint,
            api_key=api_key,
            prompt=args.prompt,
            model=args.model,
            size=args.size,
            quality=args.quality,
            timeout=args.timeout,
        )
        nbytes = save_image(resp, args.output, timeout=args.timeout)
        print(f"[ok] {args.output} ({nbytes:,} bytes in {time.monotonic() - t0:.1f}s)")
        return 0

    targets: dict[str, str] = {}
    if args.only:
        for key in args.only:
            norm = key if key.endswith(".png") else f"{key}.png"
            if norm not in ILLUSTRATIONS:
                parser.error(f"Unknown target '{key}'. Available: {', '.join(ILLUSTRATIONS)}")
            targets[norm] = ILLUSTRATIONS[norm]
    else:
        targets = dict(ILLUSTRATIONS)

    if args.skip_existing:
        targets = {k: v for k, v in targets.items() if not (args.out_dir / k).exists()}

    if not targets:
        print("Nothing to generate (all requested targets already exist).")
        return 0

    print(
        f"Generating {len(targets)} Ghibli image(s) -> {args.out_dir} "
        f"[model={args.model}, size={args.size}, quality={args.quality}, jobs={args.jobs}]",
        flush=True,
    )

    failures: list[tuple[str, Exception]] = []
    workers = max(1, min(args.jobs, len(targets)))
    with ThreadPoolExecutor(max_workers=workers) as pool:
        fut_map = {
            pool.submit(
                generate_one,
                filename=fname,
                prompt=prompt,
                out_dir=args.out_dir,
                endpoint=endpoint,
                api_key=api_key,
                model=args.model,
                size=args.size,
                quality=args.quality,
                timeout=args.timeout,
                retries=args.retries,
            ): fname
            for fname, prompt in targets.items()
        }
        for fut in as_completed(fut_map):
            fname = fut_map[fut]
            try:
                _, out_path, nbytes, elapsed = fut.result()
                print(f"[ok] {fname} -> {out_path} ({nbytes:,} bytes, {elapsed:.1f}s)", flush=True)
            except Exception as exc:  # noqa: BLE001
                failures.append((fname, exc))
                print(f"[FAIL] {fname}: {exc}", file=sys.stderr, flush=True)

    if failures:
        print(f"\n{len(failures)} image(s) failed:", file=sys.stderr)
        for fname, exc in failures:
            print(f"  - {fname}: {exc}", file=sys.stderr)
        return 1

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
