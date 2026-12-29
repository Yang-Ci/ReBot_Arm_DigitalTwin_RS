"""Run with Python Playwright and Chromium. No ROS, WebGL, network or model needed."""
from pathlib import Path
from urllib.parse import urlsplit

from playwright.sync_api import expect, sync_playwright


PUBLIC = Path(__file__).resolve().parents[1] / "public"
ASSETS = {"/index.html", "/css/rebot-sim.css", "/js/i18n.js", "/js/control-mode.js", "/js/rebot-llm.js"}


def check(browser):
    page = browser.new_page(locale="zh-CN", viewport={"width": 1440, "height": 960},
                            reduced_motion="reduce", service_workers="block")
    page.set_default_timeout(5000)
    turns, pending, errors = [], [], []
    page.on("pageerror", lambda error: errors.append(error))

    def serve(route):
        path = urlsplit(route.request.url).path
        if path in ASSETS:
            route.fulfill(path=PUBLIC / path.lstrip("/"))
        elif path == "/api/llm/health":
            route.fulfill(json={"ok": True, "default_provider": "local", "providers": [
                {"id": "local", "model": "Qwen3-1.7B-Q4_K_M"}, {"id": "cloud", "model": "example"}]})
        elif path == "/api/llm/chat":
            turns.append(route.request.post_data_json)
            pending.append(route)
        else:
            route.fulfill(status=204)

    page.route("**/*", serve)
    page.goto("http://rebot.test/index.html")
    # Load the real conversation UI without booting the WebGL scene or a ROS bridge.
    source = page.locator("#console-scripts").evaluate(
        """el => el.content.querySelector('script[src*="rebot-llm.js"]').getAttribute('src')""")
    page.add_script_tag(url=source)
    page.locator("#control-panel").evaluate("panel => panel.inert = false")
    page.click("#tab-tools")
    page.click("#llm-start")
    log = page.locator("#llm-chat-messages")
    field = page.locator("#llm-input")
    send = page.locator("#llm-send")
    provider = page.locator("#llm-provider")
    expand = page.locator("#llm-expand")
    expect(field).to_be_enabled()
    expect(send).to_be_disabled()
    expect(provider).to_have_value("local")
    grant = page.locator("#llm-hardware-enable")
    expect(grant).to_be_visible()
    expect(grant).not_to_be_checked()
    expect(grant).to_be_disabled()
    assert provider.evaluate("""select => {
        const box = select.getBoundingClientRect();
        return document.elementFromPoint(box.left + box.width / 2, box.top + box.height / 2) === select;
    }""")
    page.click(".llm-suggestions button:first-child")
    page.wait_for_selector(".llm-message-loading")
    assert turns == [{"text": "检测桌面", "provider": "local", "reset": True}]
    expect(provider).to_be_disabled()
    field.fill("下一条")
    field.press("Enter")
    expect(field).to_have_value("下一条")
    assert len(turns) == 1
    pending.pop().fulfill(json={
        "ok": True, "timing": {"model_calls": 0, "model_ms": 0, "total_ms": 80},
        "events": [{"type": "tool", "name": "detect_blocks", "via": "builtin", "result": {
            "ok": True, "source": "yolo-rgbd", "detections": [
                {"color": color, "confidence": .85, "x": .24, "y": -.299, "z": .122}
                for color in ("red", "blue", "yellow")]}}]})
    expect(log.locator(".llm-detections li")).to_have_count(3)
    expect(log.locator("small").first).to_contain_text("Y -299")
    expect(log.locator("summary")).to_contain_text("未调用模型")
    field.dispatch_event("keydown", {"key": "Enter", "isComposing": True})
    field.press("Shift+Enter")
    expect(field).to_have_value("下一条\n")
    expect(send).to_be_enabled()
    assert len(turns) == 1
    expand.click()
    expect(expand).to_have_attribute("aria-expanded", "true")
    page.keyboard.press("Escape")
    expect(expand).to_have_attribute("aria-expanded", "false")
    expect(field).to_have_value("下一条\n")
    field.press("Enter")
    page.wait_for_selector(".llm-message-loading")
    assert turns[-1]["reset"] is False
    pending.pop().fulfill(json={"ok": True, "text": "<em>example</em>" * 40})
    expect(log.locator(".llm-message-assistant").last).to_contain_text("<em>example</em>")
    expect(log.locator("em")).to_have_count(0)
    # A batch is a single request. Exercise UTF-8 split across packets, an
    # interrupted response, and a new turn after the controls are released.
    page.evaluate("""() => {
        window.originalFetch = window.fetch;
        window.fetch = (url, options) => {
            if (url !== '/api/llm/chat') return originalFetch(url, options);
            if (!options.headers.Accept.includes('application/x-ndjson')) throw Error('missing stream opt-in');
            const stream = new ReadableStream({start(c) {
                window.pushEvent = (event, last = false) => {
                    const bytes = new TextEncoder().encode(JSON.stringify(event) + '\\n');
                    const cut = bytes.findIndex(b => b > 127) + 1;
                    c.enqueue(bytes.slice(0, cut));
                    c.enqueue(bytes.slice(cut));
                    if (last) c.close();
                };
            }});
            return Promise.resolve(new Response(stream, {headers: {'Content-Type':'application/x-ndjson'}}));
        };
    }""")
    field.fill("帮我把桌子上的物块都收纳起来")
    field.press("Enter")
    page.evaluate("pushEvent({type:'progress', message:'已确认 1/3 件。正在抓取蓝色长方体。'})")
    progress = log.locator(".llm-message-loading[role=status]")
    expect(progress).to_contain_text("正在抓取蓝色长方体")
    expect(send).to_be_disabled()
    expect(provider).to_be_disabled()
    field.fill("保留的草稿")
    field.press("Enter")
    page.evaluate("pushEvent({type:'result',data:{ok:true,text:'3 件物块的落点均已复核。'}}, true)")
    expect(progress).to_have_count(0)
    expect(field).to_have_value("保留的草稿")
    expect(send).to_be_enabled()
    expect(log.locator(".llm-message-assistant").last).to_contain_text("均已复核")
    field.fill("全部收纳")
    field.press("Enter")
    page.evaluate("pushEvent({type:'progress',message:'正在复核'}, true)")
    expect(log.locator(".llm-message-error")).to_contain_text("任务可能仍在执行")
    expect(provider).to_be_enabled()
    page.evaluate("window.fetch = window.originalFetch")
    for width, height in [(1280, 720), (390, 844), (320, 667)]:
        page.set_viewport_size({"width": width, "height": height})
        page.wait_for_function("llmUI.atEnd()")
        for target in (log, page.locator(".llm-header"), page.locator(".llm-chat-input-row")):
            assert target.evaluate("el => el.scrollWidth <= el.clientWidth + 1")
    log.evaluate("el => el.scrollTop = 0")
    page.click("#llm-latest")
    page.wait_for_function("llmUI.atEnd()")
    page.evaluate("rebotI18n.setLang('en')")
    expect(expand).to_have_accessible_name("Expand chat")
    provider.select_option("cloud")
    expect(grant).to_be_hidden()
    expect(log.locator(".llm-message-user")).to_have_count(0)
    expect(log).to_contain_text("Cloud API")
    assert not errors, errors
    page.close()


if __name__ == "__main__":
    with sync_playwright() as playwright:
        chromium = playwright.chromium.launch()
        check(chromium)
        chromium.close()
        print("Chat controls, provider switching, resizing and keyboard checks passed.")
