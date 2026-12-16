// Run with playwright-core on NODE_PATH and CHROME_BIN set. All API calls are mocked.
const fs = require("node:fs");
const path = require("node:path");
const assert = require("node:assert/strict");
const { chromium } = require("playwright-core");
const read = name => fs.readFileSync(path.resolve(__dirname, "..", name), "utf8");

async function test() {
  const browser = await chromium.launch({ executablePath: process.env.CHROME_BIN, headless: true });
  try {
    const page = await browser.newPage({ viewport: { width: 390, height: 780 } });
    const errors = [];
    page.on("pageerror", error => errors.push(error.message));
    const html = read("index.html"), js = read("app.js");
    const panel = html.slice(html.indexOf('<button id="openclaw-chat-trigger"'), html.indexOf('<script src="./i18n.js'));
    await page.route("**/*", route => route.fulfill({ contentType: "text/html", body: "<!doctype html>" + panel }));
    await page.goto("http://localhost/");
    page.setDefaultTimeout(4000);
    await page.addStyleTag({ content: read("styles.css") });
    await page.addScriptTag({ content: read("i18n.js") });
    await page.addScriptTag({ content: read("assistant_tasks.js") });
    await page.addScriptTag({ content: `
      const API_BASE_URL = "";
      const task = {job_id:"a".repeat(32), robot_id:"robot1", revision:0, status:"scheduled",
        steps_done:0, steps_total:2, run_at:"2099-01-02T09:00:00+08:00",
        floors:["1F","4F"], route:["front", "office <img onerror='throw 1'>"]};
      window.calls = [];
      async function fetchJson(url, options) {
        if (url.endsWith("/session")) return {authenticated:false};
        if (!url.endsWith("/tasks")) throw Error("unexpected endpoint " + url);
        const args = JSON.parse(options.body);
        calls.push(args);
        if (args.action === "list") return {items:[task],more:false};
        if (args.revision !== task.revision++) throw Error("stale");
        if (args.action === "cancel") task.status = "cancelled";
        else task.run_at = args.run_at;
        return {reply: args.action + " received"};
      }
      ${js.slice(js.indexOf("function initOpenClawChat()"))}
    ` });
    await page.click("#openclaw-chat-trigger");
    await page.fill("#openclaw-chat-input", "draft");
    await page.click("#od-tasks-toggle");
    await page.waitForSelector(".od-state.scheduled");
    assert.equal(await page.locator(".od-job img").count(), 0);
    await page.click(".od-job-actions button");
    await page.fill("#od-tasks input", "2099-01-03T14:15");
    await page.getByText("保存", {exact:true}).click();
    await page.getByText(/2099-01-03 14:15/).first().waitFor();
    await page.evaluate(() => OpenDeliveryI18n.setLocale("en"));
    await page.getByText("Cancel booking", {exact:true}).waitFor();
    page.once("dialog", dialog => dialog.accept());
    await page.click(".od-cancel");
    await page.waitForSelector(".od-state.cancelled");
    const mutations = await page.evaluate(() => calls.filter(c => c.action !== "list"));
    assert.deepEqual(mutations.map(c => [c.action,c.revision]), [["reschedule",0],["cancel",1]]);
    assert.equal(mutations[0].run_at, "2099-01-03T14:15+08:00");
    assert.equal(await page.locator(".od-cancel").count(), 0);
    await page.setViewportSize({ width: 320, height: 640 });
    assert.ok(await page.locator("#openclaw-chat-panel").evaluate(el => el.scrollWidth <= el.clientWidth));
    await page.click("#od-tasks-toggle");
    assert.equal(await page.inputValue("#openclaw-chat-input"), "draft");
    assert.deepEqual(errors, []);
    console.log("Task list, edit, cancellation, English/Chinese, narrow layout and draft retention passed.");
  } finally { await browser.close(); }
}

test().catch(err => {console.error(err); process.exitCode = 1;});
