#!/usr/bin/env python3
"""Optional end-to-end check of the browser page (needs `pip install playwright` and Chrome or
`playwright install chromium`). Starts the app on a spare port, clicks through
Capture -> Detect -> select -> Calculate in simulated and replay mode, saves screenshots.

    python3 tools/browser_smoke.py [--chrome /usr/bin/google-chrome]
"""
import argparse
import asyncio
import os
import sys
import threading

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, ROOT)
from wba import config, server  # noqa: E402


async def run(base, chrome, out):
    from playwright.async_api import async_playwright
    async with async_playwright() as p:
        kw = {'executable_path': chrome} if chrome else {}
        b = await p.chromium.launch(args=['--no-sandbox'], **kw)
        pg = await b.new_page(viewport={'width': 1400, 'height': 1100})
        errors = []
        pg.on('pageerror', lambda e: errors.append(str(e)))
        await pg.goto(base)
        await pg.wait_for_timeout(1200)
        ok = True
        for mode, path in (('sim', None), ('replay', 'data/samples/02_two_bricks.npz')):
            await pg.select_option('#mode', mode)
            if path:
                await pg.fill('#rpath', path)
            await pg.click('#applySrc')
            want_badge = {'sim': 'SIMULATED', 'replay': 'RECORDED FRAME'}[mode]
            await pg.wait_for_function(f"document.getElementById('modeBadge').textContent === '{want_badge}'", timeout=10000)
            await pg.wait_for_timeout(600)
            await pg.click('#btnCapture')
            await pg.wait_for_function("document.querySelectorAll('#cands tbody tr').length === 0", timeout=10000)
            await pg.click('#btnDetect')
            try:      # the first YOLO run loads the model: wait for the table
                await pg.wait_for_selector('#cands tbody tr', timeout=20000)
            except Exception:  # noqa: BLE001
                pass
            rows = await pg.locator('#cands tbody tr').count()
            if rows > 1:
                await pg.locator('#cands tbody tr').nth(1).click()
                await pg.wait_for_timeout(300)
            await pg.click('#btnCorrect')
            await pg.wait_for_timeout(800)
            res = await pg.inner_text('#result')
            badge = await pg.inner_text('#capTag')
            want = {'sim': 'SIMULATED', 'replay': 'RECORDED FRAME'}[mode]
            good = want in badge and want in res and 'No movement command was sent' in res
            if mode == 'replay':        # no calibration file in a fresh checkout -> must refuse
                good &= ('Cannot convert' in res) or ('sideways offset' in res)
            ok &= good
            print(f'{mode}: {rows} candidate(s), label {badge!r}, result shown: {good}')
            await pg.screenshot(path=os.path.join(out, f'browser_{mode}.png'), full_page=True)
        await b.close()
        if errors:
            print('page errors:', errors)
        return ok and not errors


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--chrome', default=None)
    ap.add_argument('--out', default=os.path.join(ROOT, 'results'))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    s = config.load_settings()
    s['results_dir'] = a.out
    app = server.App(s, 'sim')
    srv = server.make_server(app, '127.0.0.1', 0)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    os.chdir(ROOT)
    ok = asyncio.run(run(f'http://127.0.0.1:{srv.server_address[1]}/', a.chrome, a.out))
    srv.shutdown()
    print('PASS' if ok else 'FAIL')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
