"""Optional real-browser geometry check (requires Playwright and Chromium)."""

from pathlib import Path

import pytest


def test_unequal_aspect_cameras_share_uncropped_height_at_all_viewports():
    playwright = pytest.importorskip('playwright.sync_api')
    html = (Path(__file__).parents[1] / 'web' / 'index.html').read_text()
    html = html.replace('setInterval(poll, 200);\npoll();', '')
    with playwright.sync_playwright() as runtime:
        browser = runtime.chromium.launch()
        try:
            page = browser.new_page()
            page.set_content(html)
            page.evaluate("""async () => {
              for (const [id, width, height] of [['cam', 640, 480], ['cam2', 480, 640]]) {
                const img = document.getElementById(id);
                img.hidden = false;
                img.src = 'data:image/svg+xml,' + encodeURIComponent(
                  `<svg xmlns="http://www.w3.org/2000/svg" width="${width}" height="${height}"></svg>`);
                await img.decode();
              }
              sizeCameraPreviews();
            }""")
            for width in (1600, 900, 360, 220):
                page.set_viewport_size({'width': width, 'height': 1000})
                page.evaluate("""async () => {
                  await new Promise(resolve => requestAnimationFrame(resolve));
                  sizeCameraPreviews();
                  await new Promise(resolve => requestAnimationFrame(resolve));
                }""")
                geometry = page.evaluate("""() => {
                  const box = document.getElementById('cameraViews').getBoundingClientRect();
                  return ['cam', 'cam2'].map(id => {
                    const img = document.getElementById(id);
                    const rect = img.getBoundingClientRect();
                    return {width: rect.width, height: rect.height, right: rect.right,
                            containerRight: box.right, ratio: img.naturalWidth / img.naturalHeight};
                  });
                }""")
                assert abs(geometry[0]['height'] - geometry[1]['height']) < 0.1
                assert abs(geometry[0]['width'] - geometry[1]['width']) > 1
                for image in geometry:
                    assert image['height'] <= 300.1
                    assert image['right'] <= image['containerRight'] + 0.1
                    assert abs((image['width'] - 2) / (image['height'] - 2) - image['ratio']) < 0.01
        finally:
            browser.close()
