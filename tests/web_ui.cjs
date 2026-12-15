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

test('language changes immediately, survives reload and follows device status', async () => {
  const other = await browser.newPage({viewport:{width:375,height:812}});
  try {
    await other.addInitScript(() => { window.setInterval = () => 0; });
    await other.goto(page.url());
    await other.waitForFunction(() => state && !refreshing);
    await page.click('[data-tab="settings"]');
    await page.fill('#threshold-0','345');
    await page.click('[data-tab="system"]');
    const request = page.waitForRequest(r=>r.url().endsWith('/api/settings') && r.method()==='POST');
    await page.selectOption('#language','en');
    await page.waitForSelector('html[lang=en]');
    assert.deepEqual((await request).postDataJSON(),{language:'en'});
    assert.equal(await page.inputValue('#threshold-0'),'345');
    assert.equal(await page.textContent('#bands .band strong'),'Very low');
    assert.match(await page.textContent('#diagnostics'),/Uptime/);
    await other.evaluate(()=>refresh());
    assert.equal(await other.getAttribute('html','lang'),'en');
    assert.equal(await other.evaluate(()=>settings._revision),await page.evaluate(()=>settings._revision));
    await page.reload();
    await page.waitForFunction(() => state && !refreshing && document.documentElement.lang==='en');
    for (const tab of ['overview','settings','integrations','service','system']) {
      await page.click('[data-tab="'+tab+'"]');
      const text = await page.locator('main').innerText();
      assert.deepEqual(text.split('\n').filter(t=>/[а-яіїє]/i.test(t.replace('Українська',''))),[]);
    }
    await page.route('**/api/settings',r=>r.fulfill({status:409,json:{error:'Conflict'}}));
    await page.selectOption('#language','uk');
    await page.waitForFunction(()=>!document.querySelector('#language').disabled);
    assert.equal(await page.inputValue('#language'),'en');
    assert.equal(await page.getAttribute('html','lang'),'en');
    await page.unroute('**/api/settings');
    await page.selectOption('#language','uk');
    await page.waitForSelector('html[lang=uk]');
    assert.equal(await page.textContent('#bands .band strong'),'Дуже низький');
    await page.click('[data-tab="overview"]');
  } finally { await other.close(); }
});

test('climate readings and CO2 chart switch', async () => {
  assert.equal(await page.textContent('#temperature'),'23.4 °C ↑');
  assert.equal(await page.textContent('#temperature-feeling'),'Нейтрально');
  assert.equal(await page.textContent('#humidity'),'46 %');
  await page.evaluate(()=>showClimate({fresh:true,temperature:29,humidity:23,
    temperature_band:5,humidity_band:0,temperature_direction:-1,humidity_direction:-1}));
  assert.equal(await page.textContent('#humidity'),'23 % ↓');
  assert.equal(await page.textContent('#humidity-feeling'),'Дуже сухе повітря');
  assert.equal(await page.textContent('#temperature-feeling'),'Спекотно');
  await page.evaluate(()=>showClimate({fresh:false}));
  assert.equal(await page.textContent('#temperature-feeling'),'');
  await page.evaluate(()=>showClimate(state));
  for(const bars of [true,false]){
    await page.click('[data-tab="settings"]');
    const toggle=page.locator('#setting-co2_bars');
    await toggle.setChecked(bars);
    await toggle.locator('xpath=ancestor::form').locator('button').click();
    await page.waitForFunction(v=>settings.co2_bars===v,bars);
    await page.click('[data-tab="overview"]');
    const count=await page.evaluate(()=>{
      const c=document.getElementById('chart').getContext('2d'),fill=c.fillRect;
      let n=0;
      c.fillRect=()=>n++;
      try{drawChart();}finally{c.fillRect=fill;}
      return n;
    });
    assert.equal(count>0,bars);
  }
});

test('CO2 bands pair each color with LED preview and live ppm limits', async () => {
  await page.click('[data-tab="settings"]');
  const rows = page.locator('#bands .band');
  assert.equal(await rows.count(),5);
  const saved = await page.evaluate(() => settings);
  for (let i=0;i<5;i++) {
    const row = rows.nth(i);
    const hex = saved.colors[i].map(v=>v.toString(16).padStart(2,'0')).join('');
    assert.equal(await row.locator('#color-'+i).inputValue(),'#'+hex);
    const request = page.waitForRequest(r=>r.url().endsWith('/api/action'));
    await row.locator('button').click();
    assert.deepEqual((await request).postDataJSON(),{action:'preview',color:i});
  }
  await page.fill('#threshold-0','350');
  await page.fill('#threshold-3','1600');
  assert.deepEqual(await rows.locator('.band-range span').allTextContents(),
    ['Менше ніж','350 –','601 –','1001 –','Від 1601']);
  await page.fill('#color-2','#12ab34');
  const request = page.waitForRequest(r=>r.url().endsWith('/api/settings') && r.method()==='POST');
  await page.click('#save-palette');
  saved.colors[2]=[18,171,52];
  assert.deepEqual((await request).postDataJSON(),
    {colors:saved.colors,thresholds:[350,600,1000,1600],gains:saved.gains});
  await page.waitForFunction(()=>settings.thresholds[3]===1600);
  await page.click('[data-tab="overview"]');
});

test('OLED auto cycle, manual controls and classic layout', async () => {
  const mode = page.locator('#setting-classic_oled');
  assert.equal(await mode.isChecked(),false);
  for (const id of [5,6,7,0]) {
    const request = page.waitForRequest(r => r.url().endsWith('/api/action'));
    await page.click('[data-screen="'+id+'"]');
    assert.deepEqual((await request).postDataJSON(),{action:'screen',page:id});
  }
  for (const classic of [true,false]) {
    await page.click('[data-tab="settings"]');
    await mode.setChecked(classic);
    await mode.locator('xpath=ancestor::form').locator('button').click();
    await page.waitForFunction(v => settings.classic_oled===v,classic);
    await page.click('[data-tab="overview"]');
    assert.equal(await page.locator('[data-screen]:visible').count(),classic?5:8);
  }
});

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

test('forecasts clear on stale data and completed nights have a report', async () => {
  const result=await page.evaluate(()=>{
    const old=state;
    try{
      const demo={...old,alarm_eta_min:12,alarm_target:1500,night_active:false,
        lifetime:{seconds:7200,average:740,peak:1510,above_seconds:60},
        recent_nights:{count:3,average:850,seconds:36000,peak:1510,above_seconds:120}};
      updateStatus(demo);
      const alarm=$('trend').textContent, report=$('night-title').textContent, stats=$('long-stats').textContent;
      updateStatus({...demo,alarm_eta_min:null,vent:{...demo.vent,active:true,eta_min:6}});
      const vent=$('vent-summary').textContent;
      updateStatus({...demo,fresh:false,vent:{...demo.vent,active:true,eta_min:6}});
      return [alarm,report,stats,vent,$('trend').textContent,$('vent-summary').textContent];
    }finally{updateStatus(old);}
  });
  assert.match(result[0],/1500 ppm.*12 хв/);
  assert.match(result[1],/Ранковий звіт/);
  assert.match(result[2],/740 ppm/);
  assert.match(result[2],/850 ppm/);
  assert.match(result[3],/6 хв/);
  assert.doesNotMatch(result[4]+result[5],/12 хв|6 хв/);
});

test('history sync skips unchanged slots, appends one and reloads after gaps', async () => {
  const result=await page.evaluate(async()=>{
    const calls=[],original=api,old=records;
    try{
      api=async path=>{calls.push(path);return path.includes('?cursor=')?[[0,1441,720,22,50,0]]:[[0,1,850,22,50,0]];};
      const status={boot_id:4,history_generation:0,history_seq:1440,history_count:1440};
      records=Array.from({length:1440},(_,i)=>[0,i+1,700,22,50,0]);
      historyCursor=status;
      await syncHistory(status);
      await syncHistory({...status,history_seq:1441});
      const tail=[records.length,records[0][1],records.at(-1)[1]];
      await syncHistory({...status,history_seq:1444,history_count:1});
      await syncHistory({...status,boot_id:5,history_seq:1445,history_count:1});
      await syncHistory({...status,boot_id:5,history_generation:1,history_seq:1446,history_count:1});
      api=async path=>{
        calls.push(path);
        if(path.includes('?cursor='))throw Error('History changed');
        return [[0,2,850,22,50,0],[0,3,875,22,50,0]];
      };
      await syncHistory({...status,boot_id:5,history_generation:1,history_seq:1447,history_count:2});
      return {calls,tail};
    }finally{api=original;records=old;historyCursor=null;}
  });
  assert.deepEqual(result.tail,[1440,2,1441]);
  assert.deepEqual(result.calls,['/api/history?cursor=4:0:1440','/api/history?snapshot=4:0:1444','/api/history?snapshot=5:0:1445','/api/history?snapshot=5:1:1446',
    '/api/history?cursor=5:1:1446','/api/history?snapshot=5:1:1447']);
});

test('history failure preserves status and recovers independently', async () => {
  await page.click('[data-tab="overview"]');
  const refreshNow = () => page.evaluate(async () => { historyAt=0; await refresh(); });
  const fail = r => r.fulfill({status:503,json:{error:'unavailable'}});
  await page.evaluate(()=>{historyCursor=null;});
  await page.route('**/api/history*',fail);
  await refreshNow();
  assert.equal(await page.textContent('#co2'),'846');
  assert.equal(await page.isEnabled('#vent-start'),true);
  assert.equal(await page.isVisible('#history-error'),true);
  await page.unroute('**/api/history*');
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
