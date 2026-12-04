import AxeBuilder from "@axe-core/playwright";
import { expect, test } from "@playwright/test";
import fs from "node:fs";
import http from "node:http";
import path from "node:path";

const WEB_DIR = path.resolve("web");
const MIME_TYPES = {
  ".html": "text/html; charset=utf-8",
  ".css": "text/css; charset=utf-8",
  ".js": "application/javascript; charset=utf-8",
  ".json": "application/json; charset=utf-8",
  ".webp": "image/webp",
  ".svg": "image/svg+xml",
  ".txt": "text/plain; charset=utf-8",
};

function startStaticServer() {
  return new Promise((resolve) => {
    const server = http.createServer((req, res) => {
      const reqPath = (req.url || "/").split("?")[0];
      const rel = reqPath === "/" ? "index.html" : reqPath.replace(/^\/+/, "");
      const safePath = path.resolve(WEB_DIR, rel);
      if (!safePath.startsWith(WEB_DIR) || !fs.existsSync(safePath)) {
        res.writeHead(404);
        res.end("Not Found");
        return;
      }
      const ext = path.extname(safePath).toLowerCase();
      res.writeHead(200, { "Content-Type": MIME_TYPES[ext] || "application/octet-stream" });
      fs.createReadStream(safePath).pipe(res);
    });
    server.listen(0, "127.0.0.1", () => {
      const addr = server.address();
      const port = typeof addr === "object" && addr ? addr.port : 0;
      resolve({ server, url: `http://127.0.0.1:${port}/` });
    });
  });
}

test("simulator desktop UI, keyboard reset, presets, and axe WCAG 2.2 AA audit", async ({
  page,
}) => {
  const { server, url } = await startStaticServer();
  const consoleErrors = [];
  page.on("pageerror", (err) => consoleErrors.push(err.message));
  page.on("console", (msg) => {
    if (msg.type() === "error") consoleErrors.push(msg.text());
  });

  try {
    await page.setViewportSize({ width: 1280, height: 800 });
    await page.goto(url, { waitUntil: "networkidle" });

    await expect(page.locator("h1")).toContainText("Split-Compute");
    await expect(page.locator("#hudCanvas")).toHaveAttribute("role", "img");

    // Trigger obstacle preset -> fault latches
    await page.locator('[data-preset="obstacle"]').click();
    await expect(page.locator("#simFault")).toHaveText("FAULT_OBSTACLE");
    await expect(page.locator("#simSerial")).toHaveText("ERR,LATCHED,FAULT_OBSTACLE");

    // Set distance clear (>= 20 cm) via slider and press keyboard R shortcut to reset latch
    await page.locator("#obstacleDist").fill("85");
    await page.locator("#obstacleDist").dispatchEvent("input");
    await expect(page.locator("#simFault")).toHaveText("FAULT_OBSTACLE");
    await page.keyboard.press("r");
    await expect(page.locator("#simFault")).toHaveText("OK");
    await expect(page.locator("#simState")).toContainText("ON TAPE");

    // Run axe accessibility scan against rendered page
    const axeResults = await new AxeBuilder({ page })
      .withTags(["wcag2a", "wcag2aa", "wcag21a", "wcag21aa", "wcag22aa"])
      .analyze();
    expect(axeResults.violations).toEqual([]);
    expect(consoleErrors).toEqual([]);
  } finally {
    server.close();
  }
});

test("simulator passes 320px mobile reflow with zero horizontal overflow", async ({ page }) => {
  const { server, url } = await startStaticServer();
  try {
    await page.setViewportSize({ width: 320, height: 568 });
    await page.goto(url, { waitUntil: "networkidle" });

    const scrollWidth = await page.evaluate(() => document.documentElement.scrollWidth);
    const clientWidth = await page.evaluate(() => document.documentElement.clientWidth);
    expect(scrollWidth).toBeLessThanOrEqual(clientWidth);

    const axeMobile = await new AxeBuilder({ page }).withTags(["wcag2a", "wcag2aa"]).analyze();
    expect(axeMobile.violations).toEqual([]);
  } finally {
    server.close();
  }
});
