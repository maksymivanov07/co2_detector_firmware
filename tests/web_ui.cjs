// Run against tests/browser_preview.py only. Requires Playwright.
const assert = require('node:assert/strict');
const {test, before, after} = require('node:test');
const playwright = require('playwright');
let browser, page;
before(async () => {
  browser = await playwright[process.env.BROWSER || 'chromium'].launch();
  page = await browser.newPage();
  page.setDefaultTimeout(5000);
  await page.addInitScript(() => { window.setInterval = () => 0; });
  await page.goto('http://127.0.0.1:8765/');
  await page.waitForFunction(() => historyAt > 0 && !refreshing);
});
after(async () => { await browser?.close(); });

test('LED toggle and OLED edit share the current revision', async () => {
  const led = page.locator('#setting-led_enabled');
  const old = await led.isChecked();
  const writes = [];
  page.on('request', r => {
    if (r.method()==='POST' && r.url().endsWith('/api/settings')) writes.push(r.postDataJSON());
  });
  await page.click('[data-tab="settings"]');
  const oled = page.locator('#setting-oled_day');
  const value = Number(await oled.inputValue())===250 ? 249 : 250;
  await oled.evaluate((e,v) => { e.value=v; e.dispatchEvent(new Event('input')); }, value);
  await page.click('[data-tab="overview"]');
  await page.locator('#led-toggle').click();
  await page.waitForFunction(old => state.led_enabled !== old, old);
  assert.equal(await led.isChecked(), !old);
  await page.click('[data-tab="settings"]');
  assert.equal(Number(await oled.inputValue()),value);
  await oled.locator('xpath=ancestor::form').locator('button').click();
  await page.waitForFunction(v => settings.oled_day===v,value);
  assert.deepEqual(writes,[{led_enabled:!old},{oled_day:value}]);
  assert.equal(await page.evaluate(() => settings.led_enabled), !old);
  // Simulate a second client updating the device.
  await page.evaluate(async () => {
    const r=await fetch('/api/settings',{method:'POST',headers:{
      'X-CO2-Request':'1','X-CO2-Revision':String(settings._revision)
    },body:'{}'});
    if(!r.ok)throw Error('second client failed');
  });
  await oled.evaluate(e => { e.value=240; });
  const conflict=page.waitForResponse(r => r.url().endsWith('/api/settings') && r.status()===409);
  await oled.locator('xpath=ancestor::form').locator('button').click();
  await conflict;
  await page.waitForFunction(() => document.getElementById('toast').textContent.includes('Settings changed'));
  assert.equal(await oled.inputValue(),'240');
  await page.reload();
  await page.waitForFunction(() => historyAt > 0 && !refreshing);
});

test('history failure preserves status and recovers independently', async () => {
  await page.click('[data-tab="overview"]');
  const refreshNow = () => page.evaluate(async () => { historyAt=0; await refresh(); });
  const fail = r => r.fulfill({status:503,json:{error:'unavailable'}});
  await page.route('**/api/history',fail);
  await refreshNow();
  assert.equal(await page.textContent('#co2'),'846');
  assert.equal(await page.isEnabled('#vent-start'),true);
  assert.equal(await page.isVisible('#history-error'),true);
  await page.unroute('**/api/history');
  await refreshNow();
  assert.equal(await page.isVisible('#history-error'),false);
  await page.route('**/api/status',fail);
  await refreshNow();
  assert.equal(await page.textContent('#co2'),'—');
  assert.equal(await page.isEnabled('#vent-start'),false);
  await page.unroute('**/api/status');
  await refreshNow();
});

test('restore reloads controls and revision', async () => {
  page.once('dialog', dialog => dialog.accept());
  const value=!(await page.isChecked('#setting-led_enabled'));
  await page.setInputFiles('#restore-file',{name:'copy.json',mimeType:'application/json',
    buffer:Buffer.from(JSON.stringify({led_enabled:value}))});
  await page.waitForFunction(v => settings?.led_enabled===v &&
    document.querySelector('#setting-led_enabled')?.checked===v, value);
  assert.equal(await page.evaluate(async () => settings._revision ===
    (await (await fetch('/api/settings')).json())._revision),true);
});


test('restore requiring restart blocks stale edits', async () => {
  await page.route('**/api/settings', r => r.fulfill({json:{ok:true,reboot:true,revision:42}}));
  page.once('dialog', dialog => dialog.accept());
  await page.setInputFiles('#restore-file',{name:'copy.json',mimeType:'application/json',
    buffer:Buffer.from(JSON.stringify({wifi_enabled:false}))});
  await page.waitForFunction(() => settings._revision===42);
  for(const id of ['setting-led_enabled','led-toggle','save-palette','restore'])
    assert.equal(await page.isDisabled('#'+id),true);
});
