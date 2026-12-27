#!/usr/bin/env python3
"""Headless Chromium visual QA capture at 1440x900 and 390x844 (idle + mid-attack)."""

from __future__ import annotations

import subprocess
import sys
import time
from pathlib import Path

from playwright.sync_api import sync_playwright

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "qa-screenshots"
OUT.mkdir(parents=True, exist_ok=True)


def main() -> int:
    srv = subprocess.Popen(
        ["npx", "vite", "preview", "--host", "127.0.0.1", "--port", "4173", "--strictPort"],
        cwd=str(ROOT / "web"),
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )
    time.sleep(2.0)
    errors: list[str] = []
    try:
        with sync_playwright() as p:
            browser = p.chromium.launch(headless=True)
            # Desktop 1440x900
            ctx = browser.new_context(viewport={"width": 1440, "height": 900})
            page = ctx.new_page()
            page.on("pageerror", lambda e: errors.append(f"pageerror: {e}"))
            page.on(
                "console",
                lambda msg: errors.append(f"console.{msg.type}: {msg.text}")
                if msg.type == "error"
                else None,
            )
            page.goto("http://127.0.0.1:4173/", wait_until="networkidle")
            page.wait_for_timeout(1200)
            # Check horizontal overflow
            ov_desktop = page.evaluate(
                "() => document.documentElement.scrollWidth - window.innerWidth"
            )
            page.screenshot(path=str(OUT / "desktop_idle_gdl90.png"), full_page=True)

            # Mid-attack: GPS Step-Jump + Phantom Intruder on GDL-90
            page.click("#attack-gps_step_jump")
            page.wait_for_timeout(250)
            page.click("#attack-phantom_intruder")
            page.wait_for_timeout(350)
            page.screenshot(path=str(OUT / "desktop_attack_gdl90.png"), full_page=True)

            # Switch to MAVLink VTOL Patrol + Baro-GPS Altitude Meaconing
            page.click("#mode-mavlink")
            page.wait_for_timeout(1000)
            page.click("#attack-baro_meaconing")
            page.wait_for_timeout(350)
            page.screenshot(path=str(OUT / "desktop_attack_mavlink.png"), full_page=True)

            # Also check Replay & CRC tamper highlights
            page.click("#attack-replay_tamper")
            page.wait_for_timeout(150)
            page.click("#attack-replay_tamper")
            page.wait_for_timeout(300)
            page.screenshot(path=str(OUT / "desktop_tamper_mavlink.png"), full_page=True)
            ctx.close()

            # Mobile 390x844
            m_ctx = browser.new_context(viewport={"width": 390, "height": 844})
            m_page = m_ctx.new_page()
            m_page.on("pageerror", lambda e: errors.append(f"mobile pageerror: {e}"))
            m_page.goto("http://127.0.0.1:4173/", wait_until="networkidle")
            m_page.wait_for_timeout(1000)
            ov_mobile = m_page.evaluate(
                "() => document.documentElement.scrollWidth - window.innerWidth"
            )
            m_page.screenshot(path=str(OUT / "mobile_idle_gdl90.png"), full_page=True)
            m_page.click("#attack-gps_step_jump")
            m_page.wait_for_timeout(350)
            m_page.screenshot(path=str(OUT / "mobile_attack_gdl90.png"), full_page=True)
            m_ctx.close()
            browser.close()

            print(f"Desktop overflow px: {ov_desktop}, Mobile overflow px: {ov_mobile}")
            if errors:
                print("Console/page errors:", errors)
                return 1
            print("Screenshots saved to qa-screenshots/")
            return 0
    finally:
        srv.terminate()
        try:
            srv.wait(timeout=3)
        except subprocess.TimeoutExpired:
            srv.kill()


if __name__ == "__main__":
    raise SystemExit(main())
