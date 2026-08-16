#!/usr/bin/env python3
"""
Generate or edit images with OpenAI GPT Image.

Requirements:
  pip install openai

Environment:
  set OPENAI_API_KEY=your_api_key

Examples:
  python generate_openai_image.py ^
    --prompt-file prompts/hardware_connection_prompt.txt ^
    --output ../generated_assets/hardware_connection_ai.png

  python generate_openai_image.py ^
    --prompt-file prompts/technical_logic_prompt.txt ^
    --output ../generated_assets/technical_logic_ai.png ^
    --size 1536x1024 --quality high

  python generate_openai_image.py ^
    --mode edit ^
    --image ref.png ^
    --prompt "Redraw this into a clean academic diagram with aligned boxes." ^
    --output redraw.png
"""

from __future__ import annotations

import argparse
import base64
import json
import os
from pathlib import Path
from typing import Optional

from openai import OpenAI


DEFAULT_MODEL = "gpt-image-2"
DEFAULT_CODEX_AUTH = Path.home() / ".codex" / "auth.json"


def read_prompt(prompt: Optional[str], prompt_file: Optional[Path]) -> str:
    if prompt:
        return prompt.strip()
    if prompt_file:
        return prompt_file.read_text(encoding="utf-8").strip()
    raise SystemExit("error: provide --prompt or --prompt-file")


def save_b64_image(image_b64: str, output_path: Path) -> None:
    output_path.parent.mkdir(parents=True, exist_ok=True)
    output_path.write_bytes(base64.b64decode(image_b64))


def load_api_key(
    explicit_api_key: Optional[str],
    auth_file: Optional[Path],
) -> str:
    if explicit_api_key:
        return explicit_api_key.strip()

    env_api_key = os.getenv("OPENAI_API_KEY")
    if env_api_key:
        return env_api_key.strip()

    auth_path = auth_file or DEFAULT_CODEX_AUTH
    if auth_path.exists():
        try:
            data = json.loads(auth_path.read_text(encoding="utf-8-sig"))
        except json.JSONDecodeError as exc:
            raise SystemExit(f"error: failed to parse auth file: {auth_path}") from exc

        auth_api_key = data.get("OPENAI_API_KEY")
        if isinstance(auth_api_key, str) and auth_api_key.strip():
            return auth_api_key.strip()

    raise SystemExit(
        "error: no API key found; provide --api-key, set OPENAI_API_KEY, "
        "or place OPENAI_API_KEY in ~/.codex/auth.json"
    )


def generate_image(
    client: OpenAI,
    model: str,
    prompt: str,
    size: str,
    quality: str,
    output_path: Path,
) -> None:
    result = client.images.generate(
        model=model,
        prompt=prompt,
        size=size,
        quality=quality,
    )
    image_b64 = result.data[0].b64_json
    save_b64_image(image_b64, output_path)


def edit_image(
    client: OpenAI,
    model: str,
    prompt: str,
    image_path: Path,
    mask_path: Optional[Path],
    size: str,
    quality: str,
    output_path: Path,
) -> None:
    with image_path.open("rb") as image_file:
        if mask_path is None:
            result = client.images.edit(
                model=model,
                image=image_file,
                prompt=prompt,
                size=size,
                quality=quality,
            )
        else:
            with mask_path.open("rb") as mask_file:
                result = client.images.edit(
                    model=model,
                    image=image_file,
                    mask=mask_file,
                    prompt=prompt,
                    size=size,
                    quality=quality,
                )

    image_b64 = result.data[0].b64_json
    save_b64_image(image_b64, output_path)


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Generate or edit images with OpenAI GPT Image."
    )
    parser.add_argument(
        "--mode",
        choices=("generate", "edit"),
        default="generate",
        help="generate: text to image; edit: edit a reference image",
    )
    parser.add_argument("--prompt", help="prompt text")
    parser.add_argument(
        "--prompt-file",
        type=Path,
        help="UTF-8 prompt file path",
    )
    parser.add_argument(
        "--output",
        type=Path,
        required=True,
        help="output image path, for example ../generated_assets/foo.png",
    )
    parser.add_argument(
        "--model",
        default=DEFAULT_MODEL,
        help=f"image model, default: {DEFAULT_MODEL}",
    )
    parser.add_argument(
        "--size",
        default="1536x1024",
        help="image size, for example 1024x1024, 1536x1024, 1024x1536, auto",
    )
    parser.add_argument(
        "--quality",
        default="high",
        choices=("low", "medium", "high", "auto"),
        help="rendering quality",
    )
    parser.add_argument(
        "--image",
        type=Path,
        help="reference image path for --mode edit",
    )
    parser.add_argument(
        "--mask",
        type=Path,
        help="optional mask image path for --mode edit",
    )
    parser.add_argument(
        "--api-key",
        help="optional API key passed only for this run",
    )
    parser.add_argument(
        "--auth-file",
        type=Path,
        default=DEFAULT_CODEX_AUTH,
        help=f"auth file path, default: {DEFAULT_CODEX_AUTH}",
    )
    return parser


def main() -> None:
    parser = build_parser()
    args = parser.parse_args()

    prompt = read_prompt(args.prompt, args.prompt_file)
    api_key = load_api_key(args.api_key, args.auth_file)
    client = OpenAI(api_key=api_key)

    if args.mode == "generate":
        generate_image(
            client=client,
            model=args.model,
            prompt=prompt,
            size=args.size,
            quality=args.quality,
            output_path=args.output,
        )
    else:
        if args.image is None:
            raise SystemExit("error: --mode edit requires --image")
        edit_image(
            client=client,
            model=args.model,
            prompt=prompt,
            image_path=args.image,
            mask_path=args.mask,
            size=args.size,
            quality=args.quality,
            output_path=args.output,
        )

    print(f"saved image to: {args.output}")


if __name__ == "__main__":
    main()
