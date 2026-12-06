// Takes docs/screenshot.png of the running page (needs Playwright and Chromium).
// Usage: node tools/screenshot.mjs http://localhost:8000/ docs/screenshot.png
import { chromium } from 'playwright';

const [, , url = 'http://localhost:8000/', out = 'docs/screenshot.png'] = process.argv;
const browser = await chromium.launch();
const page = await browser.newPage({ viewport: { width: 1440, height: 900 } });
const errors = [];
page.on('pageerror', e => errors.push(e.message));
await page.goto(url);
await page.waitForTimeout(1500);
await page.click('#tune');
await page.click('#ident');
await page.waitForTimeout(1200);
await page.click('#dist');
await page.waitForTimeout(2500);
await page.screenshot({ path: out });
await browser.close();
if (errors.length) { console.error(errors); process.exit(1); }
