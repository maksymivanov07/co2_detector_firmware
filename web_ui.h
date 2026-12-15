#pragma once
// No CDN, cloud service or external assets: served directly by the monitor.
const char WEB_UI[] PROGMEM = R"CO2HTML(<!doctype html>
<html lang="uk"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><meta name="theme-color" content="#000000"><title>CO₂ Monitor</title>
<style>
:root{color-scheme:dark;--bg:#000000;--card:#111110;--line:#393832;--text:#f7f5eb;--muted:#bcb9ab;--accent:#ffd600;--warn:#ff994d}*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--text);font:15px/1.5 system-ui,-apple-system,sans-serif}main{max-width:1100px;margin:auto;padding:26px 24px 70px}header{display:flex;align-items:center;justify-content:space-between;gap:16px;margin-bottom:32px}.brand{font-size:20px;font-weight:750;letter-spacing:-.5px}.brand small{color:var(--muted);font-size:12px;margin-left:10px;font-weight:400}.status{font-size:12px;color:var(--accent)}nav{display:flex;gap:8px;overflow:auto;padding-bottom:14px;margin-bottom:12px;border-bottom:1px solid var(--line)}button,.button{font:inherit;cursor:pointer;border:1px solid var(--line);background:transparent;color:var(--text);border-radius:10px;padding:10px 15px;text-decoration:none;display:inline-block}button:hover,.button:hover{border-color:var(--accent)}button:disabled{opacity:.4;cursor:wait}nav button{white-space:nowrap;border-color:transparent;color:var(--muted)}nav button[aria-selected=true],.primary{background:var(--accent);color:var(--bg);border-color:var(--accent)}h1{font-size:30px;line-height:1.15;margin:26px 0 8px;letter-spacing:-1px}h2{font-size:17px;margin:0 0 16px}h3{font-size:14px;margin:20px 0 8px}.sub,p.help{color:var(--muted);font-size:13px}.grid{display:grid;grid-template-columns:repeat(3,1fr);gap:14px}.card{background:var(--card);border:1px solid var(--line);border-radius:16px;padding:22px;margin-top:16px}.hero{grid-column:span 2;position:relative}.hero .value,.metric{color:var(--accent)}.hero .value{font-size:clamp(52px,9vw,90px);line-height:1.1;font-weight:600;letter-spacing:-5px;margin:12px 0}.unit{font-size:18px;letter-spacing:0;color:var(--muted);margin-left:10px}.label{color:var(--muted);font-size:12px;text-transform:uppercase;letter-spacing:1px}.metric{font-size:30px;margin:8px 0}.pill{display:inline-block;border:1px solid var(--line);border-radius:30px;font-size:12px;padding:5px 10px;margin-right:6px}.warning{color:var(--warn)}.row{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}.actions{display:flex;gap:10px;flex-wrap:wrap;margin-top:16px}canvas{width:100%;height:240px;display:block;margin-top:20px}.two{display:grid;grid-template-columns:1fr 1fr;gap:16px}.formgrid{display:grid;grid-template-columns:repeat(2,minmax(0,1fr));gap:18px}label{display:flex;flex-direction:column;gap:7px;color:var(--muted);font-size:13px}input,select{width:100%;font:inherit;color:var(--text);background:var(--bg);border:1px solid var(--line);border-radius:8px;padding:10px;min-height:42px}input[type=checkbox]{width:22px;height:22px;min-height:0;accent-color:var(--accent)}input[type=color]{padding:3px;max-width:100px}input[type=range]{padding:0;accent-color:var(--accent)}.check{flex-direction:row;align-items:center;justify-content:space-between;border-bottom:1px solid var(--line);padding:8px 0}.wide{grid-column:1/-1}.settings-note{border-left:3px solid var(--accent);padding:8px 14px;margin:18px 0;color:var(--muted)}.page[hidden],button[hidden]{display:none}table{width:100%;border-collapse:collapse;font-size:13px}td,th{padding:9px 6px;border-bottom:1px solid var(--line);text-align:left}th{color:var(--muted);font-weight:500}pre{white-space:pre-wrap;font:12px/1.7 ui-monospace,monospace;word-break:break-word;color:var(--muted)}code{font-size:13px}.pin{font-size:32px;letter-spacing:3px;font-variant-numeric:tabular-nums}#toast{position:fixed;bottom:24px;left:50%;transform:translateX(-50%);max-width:90%;padding:14px 20px;background:var(--accent);color:var(--bg);border-radius:12px;box-shadow:0 10px 40px #0008;z-index:5}#toast[hidden]{display:none}.error{color:var(--warn)}.spaced{margin-top:24px}footer{color:var(--muted);font-size:12px;margin-top:30px}progress{width:100%;height:12px;accent-color:var(--accent)}button:focus-visible,input:focus-visible,select:focus-visible,a:focus-visible{outline:2px solid var(--accent);outline-offset:3px}@media(max-width:650px){main{padding:18px 16px 60px}.grid,.two{grid-template-columns:1fr}.hero{grid-column:auto}.formgrid{grid-template-columns:1fr}.card{padding:18px}.brand small{display:block;margin:2px 0 0}h1{font-size:26px}canvas{height:210px}.wide{grid-column:auto}}
.band{display:grid;grid-template-columns:1.5fr 100px 1fr 1.25fr;gap:16px;align-items:center;padding:12px 0;border-bottom:1px solid var(--line)}
.band-head,.band-range{color:var(--muted);font-size:13px}
.band-range{display:flex;align-items:center;gap:8px;font-variant-numeric:tabular-nums;white-space:nowrap}
.band-range span{width:70px}
.band-range input{width:90px;font-size:15px}
.band button{justify-self:start;font-size:13px}
.gains{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:12px;margin-top:20px}
@media(max-width:720px){
.band{grid-template-columns:minmax(36px,100px) 58px minmax(134px,1fr);gap:6px}
.band input[type=color]{min-width:0}
.band-range span{width:40px;text-align:right}
.band:last-child .band-range span{width:auto}
#bands .band:first-child .band-range span{font-size:0}
#bands .band:first-child .band-range span:before{content:"<";font-size:15px}
.band strong{grid-column:1/-1}
.band-head{display:none}
.band button{white-space:nowrap;padding:6px 3px;min-height:42px;width:100%}
.band-range input{padding:6px;font-size:13px}
.band-range input{width:68px}
.band-range{gap:4px}
.band-range:after{content:"ppm";font-size:11px}
.gains{gap:6px}
}
.language{display:flex;align-items:center;justify-content:space-between;gap:14px;flex-wrap:wrap}
.language label{color:var(--text);font-size:18px;font-weight:700}
.language .help{margin:4px 0 0}
.language-picker{position:relative;flex:1 1 210px;max-width:260px}
.language-picker select{appearance:none;-webkit-appearance:none;font-size:16px;padding-right:36px;min-height:44px}
.language-picker:after{content:"";position:absolute;right:17px;top:16px;width:8px;height:8px;border:solid var(--accent);border-width:0 2px 2px 0;transform:rotate(45deg);pointer-events:none}
#setting-co2_bars{appearance:none;flex:none;width:40px;height:24px;padding:3px;background:var(--line);border:0;border-radius:20px;cursor:pointer}
#setting-co2_bars:before{content:"";display:block;width:18px;height:18px;border-radius:50%;background:var(--text)}
#setting-co2_bars:checked{background:var(--accent)}
#setting-co2_bars:checked:before{transform:translateX(16px);background:var(--bg)}
</style></head><body><main>
<header><div class="brand">CO₂ Monitor <small>Повітря у твоєму просторі</small></div><span class="status" id="connection">Підключення…</span></header>
<nav aria-label="Розділи"><button data-tab="overview" aria-selected="true">Огляд</button><button data-tab="settings">Налаштування</button><button data-tab="integrations">Підключення</button><button data-tab="service">Калібрування</button><button data-tab="system">Система</button></nav>
<section class="page" id="overview"><h1>Знати, коли провітрити.</h1><p class="sub">Поточні покази, зміни протягом дня та результати провітрювання.</p>
<div class="grid"><div class="card hero"><div class="row"><span class="label">Вуглекислий газ</span><span id="mode" class="pill">—</span></div><div class="value"><span id="co2">—</span><span class="unit">ppm</span></div><div id="advice">Очікуємо вимірювання</div><div class="sub spaced" id="trend">Для тенденції потрібно щонайменше 3 хвилини даних</div></div><div class="card"><div class="label">Температура</div><div class="metric" id="temperature">—</div><div class="sub" id="temperature-feeling"></div><div class="label spaced">Вологість</div><div class="metric" id="humidity">—</div><div class="sub" id="humidity-feeling"></div></div></div>
<div class="card"><div class="row"><h2>Як змінювалося CO₂</h2><div><button id="hour" class="primary">Година</button> <button id="day">Доба</button></div></div><canvas id="chart" role="img" aria-label="Графік CO₂ за вибраний період"></canvas><div class="row sub"><span id="history-error" role="status" hidden>Не вдалося оновити графік. Повторимо спробу.</span><span id="chart-info">Історія накопичується щохвилини</span><a class="button" href="/api/history.csv">Завантажити CSV</a></div></div>
<div class="two"><div class="card"><h2 id="night-title">Підсумок ночі</h2><p id="night-summary" class="sub">Поки немає даних.</p></div><div class="card"><h2>Провітрювання</h2><p id="vent-summary" class="sub">Почни сесію перед відкриванням вікна.</p><div class="actions"><button class="primary" id="vent-start">Почати</button><button id="vent-stop">Завершити</button></div></div></div>
<div class="card" id="long-stats" hidden><h2>Статистика CO₂</h2>
<div class="two"><div><strong>Від запуску</strong><p id="lifetime" class="sub"></p></div>
<div><strong id="recent-title">Завершені ночі</strong><p id="recent" class="sub"></p></div></div>
<p class="help">Враховано лише час зі свіжими показами. Після перезапуску підрахунок починається заново.</p></div>
<div class="card"><div class="row"><h2>Пристрій поруч</h2><button id="led-toggle">Підсвітка</button></div><div class="actions"><button data-screen="0">Основний екран</button><button data-screen="5" hidden>CO₂</button><button data-screen="6" hidden>Температура</button><button data-screen="7" hidden>Вологість</button><button data-screen="1">Графік години</button><button data-screen="2">Графік доби</button><button data-screen="3">Ніч / провітрювання</button><button data-screen="4">Підключення</button></div><p class="help">Вибрана сторінка з’явиться на OLED на 60 секунд. Потім повернеться основний екран.</p></div></section>
<section class="page" id="settings" hidden><h1>Налаштуй під себе.</h1><p class="sub">Повзунки показують яскравість на пристрої на 10 секунд; кнопка збереження застосовує її постійно. Кожна група зберігається окремо. Параметри залишаються після вимкнення живлення.</p><div id="settings-forms"></div><div class="card"><h2>Рівні CO₂ та кольори LED</h2>
<p class="help">Натисни на колір, щоб змінити його. Кнопка «На LED» показує збережений колір на 10 секунд. Для перегляду ввімкни підсвітку.</p>
<div id="palette">
<div class="band band-head" aria-hidden="true"><span>Рівень CO₂</span><span>Колір</span><span>Перегляд</span><span>Діапазон, ppm</span></div>
<div id="bands"></div><div class="gains" id="gains"></div>
</div><div class="actions"><button id="save-palette" class="primary">Зберегти палітру</button></div></div></section>
<section class="page" id="integrations" hidden><h1>Телефон, дім і монітор.</h1><p class="sub">Мережеві зміни перезапускають пристрій. За відсутності домашнього Wi-Fi мережа налаштування повернеться автоматично.</p><div id="network-forms"></div><div class="card"><div class="row"><h2>Apple Home</h2><span id="hk-state" class="pill">—</span></div><p class="help">Підключи монітор і iPhone до домашньої мережі. У «Домі»: додати аксесуар → інші варіанти → CO₂ Monitor → ввести код. Для цієї інтеграції HomeSpan потрібен домашній центр HomePod або Apple TV.</p><div class="pin" id="pairing-code">—</div><div class="actions"><button id="hk-show">Показати код на OLED</button><button id="hk-reset">Скинути сполучення</button></div><p class="help">Це саморобний аксесуар без сертифікації Apple. За помилки сенсора HomeKit передає стан несправності; деякі версії «Дому» можуть залишати останнє числове значення. Детальну свіжість видно тут.</p></div></section>
<section class="page" id="service" hidden><h1>Точність починається тут.</h1><p class="sub">Проводь процедури окремо, у стабільних умовах. Результат кожної перевірки з’явиться на цій сторінці.</p>
<div class="card"><h2>Датчик освітлення</h2><p class="help">1. Закрий TEMT6000 та запиши темну точку. 2. Відкрий і встанови звичайне денне освітлення. 3. Запиши світлу точку й збережи. Кожне вимірювання триває 5 секунд.</p><div class="actions"><button data-action="cal_dark">1 · Темна точка</button><button data-action="cal_bright">2 · Світла точка</button><button data-action="cal_apply" class="primary">3 · Зберегти</button></div><p id="cal-result">—</p><p class="sub" id="cal-values">—</p></div>
<div class="card"><h2>Чи бачить датчик власну підсвітку?</h2><p class="help">Не змінюй освітлення кімнати протягом 21 секунди. Пристрій перевірить вимкнену індикацію, R/G/B, OLED, їх поєднання та повторно вимкнену індикацію. Під час тесту LED може світитися з денною яскравістю.</p><button id="optical-start">Почати перевірку</button><p id="optical-state" class="sub">Ще не виконано</p><table><thead><tr><th>Стан</th><th>ADC</th><th>Різниця з темною індикацією</th></tr></thead><tbody id="optical-results"></tbody></table></div>
<div id="sensor-form"></div>
<div class="card"><h2>Обслуговування SCD40</h2><p id="sensor-info" class="sub">—</p><button data-action="self_test">Самоперевірка сенсора</button><p class="help">Самоперевірка зупиняє вимірювання приблизно на 10 секунд, після чого вони відновляться.</p><h3>Примусове калібрування CO₂</h3><p class="help">Потрібен відомий еталон, стабільне середовище та щонайменше 3 хвилини безперервної роботи в поточному режимі. Не підставляй довільне значення «свіжого повітря».</p><label>Еталонна концентрація, ppm<input id="frc-reference" type="number" min="400" max="2000" placeholder="400–2000"></label><div class="actions"><button id="frc-start">Калібрувати за еталоном</button></div><p id="sensor-result">—</p></div></section>
<section class="page" id="system" hidden><h1>Система й обслуговування.</h1>
<div class="card language"><div><label for="language">Мова</label>
<p class="help">Для вебпанелі та екрана пристрою.</p></div>
<div class="language-picker">
<select id="language" disabled><option value="uk" lang="uk">Українська</option><option value="en" lang="en">English</option></select></div></div>
<div class="card"><h2>Діагностика</h2><pre id="diagnostics">—</pre></div><div class="card"><h2>Резервна копія налаштувань</h2><p class="help">Копія не містить паролів Wi-Fi, MQTT та сполучення Apple Home. Відновлення перевіряє всі значення перед застосуванням.</p><div class="actions"><a class="button" href="/api/backup">Завантажити JSON</a><button id="restore">Відновити з JSON</button><input id="restore-file" type="file" accept=".json,application/json" hidden></div></div>
<div class="card"><h2>Оновлення прошивки</h2><p class="help">Обери application .bin саме для своєї плати й цього проєкту (не merged/bootloader). Не вимикай живлення. Нова версія має підтвердити працездатність; якщо цього не станеться, завантажувач може повернути попередню версію.</p><input id="firmware-file" type="file" accept=".bin"><div class="actions"><button class="primary" id="firmware-upload">Завантажити прошивку</button></div><p id="upload-state" class="sub"></p><progress id="upload-progress" max="100" value="0" hidden></progress></div>
<div class="card"><h2>Архів і відновлення доступу</h2><p class="help">Архів зберігається пакетами раз на 15 хвилин за ввімкненого архівування й синхронізованого часу. Первинне форматування стирає лише архів, не налаштування.</p><div class="actions"><button id="format">Форматувати архів</button><button id="wifi-reset">Скинути Wi-Fi</button><button data-action="reboot">Перезапустити</button></div><p class="help">Через USB/Serial, 115200 бод: <code>access</code> показує пароль і відкриває мережу налаштування; <code>wifi SSID|PASSWORD</code> змінює мережу; <code>wifi reset</code> скидає її.</p></div><div class="card"><h2>Події цього запуску</h2><pre id="events">—</pre></div></section>
<footer>CO₂ Monitor <span id="version"></span> · Усі дані обробляються локально. Мережевий час використовує NTP; MQTT працює лише за твоїм налаштуванням.</footer>
</main><div id="toast" role="status" hidden></div>
<script>
'use strict';
const $=id=>document.getElementById(id);
let state=null,settings=null,records=[],windowSize=60,uploading=false,refreshing=false,historyAt=0,toastTimer;

let language='uk',localizeBands=()=>{};
const tr=(uk,en)=>language==='en'?en:uk;
const labels={
  "Повітря у твоєму просторі": "The air in your space",
  "Підключення…": "Connecting…",
  "Розділи": "Sections",
  "Огляд": "Overview",
  "Налаштування": "Settings",
  "Підключення": "Connections",
  "Калібрування": "Calibration",
  "Система": "System",
  "Знати, коли провітрити.": "Know when to air out the room.",
  "Поточні покази, зміни протягом дня та результати провітрювання.": "Current readings, daily trends and ventilation results.",
  "Вуглекислий газ": "Carbon dioxide",
  "Очікуємо вимірювання": "Waiting for a reading",
  "Для тенденції потрібно щонайменше 3 хвилини даних": "Trends need at least 3 minutes of data",
  "Температура": "Temperature",
  "Вологість": "Humidity",
  "Як змінювалося CO₂": "CO₂ over time",
  "Година": "Hour",
  "Доба": "Day",
  "Графік CO₂ за вибраний період": "CO₂ chart for the selected period",
  "Не вдалося оновити графік. Повторимо спробу.": "Could not update the chart. Retrying soon.",
  "Історія накопичується щохвилини": "History updates every minute",
  "Завантажити CSV": "Download CSV",
  "Підсумок ночі": "Night summary",
  "Поки немає даних.": "No data yet.",
  "Провітрювання": "Ventilation",
  "Почни сесію перед відкриванням вікна.": "Start a session before opening the window.",
  "Почати": "Start",
  "Завершити": "Finish",
  "Статистика CO₂": "CO₂ statistics",
  "Від запуску": "Since startup",
  "Завершені ночі": "Completed nights",
  "Враховано лише час зі свіжими показами. Після перезапуску підрахунок починається заново.": "Only time with fresh readings counts. Statistics reset on restart.",
  "Пристрій поруч": "Device controls",
  "Підсвітка": "LED light",
  "Основний екран": "Main screen",
  "Графік години": "Hourly chart",
  "Графік доби": "Daily chart",
  "Ніч / провітрювання": "Night / ventilation",
  "Вибрана сторінка з’явиться на OLED на 60 секунд. Потім повернеться основний екран.": "The selected page stays on the OLED for 60 seconds before the main screen returns.",
  "Налаштуй під себе.": "Make it yours.",
  "Повзунки показують яскравість на пристрої на 10 секунд; кнопка збереження застосовує її постійно. Кожна група зберігається окремо. Параметри залишаються після вимкнення живлення.": "Sliders preview brightness on the device for 10 seconds. Save each group separately to keep your settings after power loss.",
  "Рівні CO₂ та кольори LED": "CO₂ levels and LED colors",
  "Натисни на колір, щоб змінити його. Кнопка «На LED» показує збережений колір на 10 секунд. Для перегляду ввімкни підсвітку.": "Select a color to edit it. Turn on the LED and choose “Preview” to see the saved color for 10 seconds.",
  "Рівень CO₂": "CO₂ level",
  "Колір": "Color",
  "Перегляд": "Preview",
  "Діапазон, ppm": "Range, ppm",
  "Зберегти палітру": "Save palette",
  "Телефон, дім і монітор.": "Phone, home and monitor.",
  "Мережеві зміни перезапускають пристрій. За відсутності домашнього Wi-Fi мережа налаштування повернеться автоматично.": "Network changes restart the device. The setup network returns automatically if your home Wi-Fi is unavailable.",
  "Підключи монітор і iPhone до домашньої мережі. У «Домі»: додати аксесуар → інші варіанти → CO₂ Monitor → ввести код. Для цієї інтеграції HomeSpan потрібен домашній центр HomePod або Apple TV.": "Connect the monitor and iPhone to your home network. In Apple Home, choose Add Accessory → More Options → CO₂ Monitor and enter the code. This HomeSpan integration requires a HomePod or Apple TV as a home hub.",
  "Показати код на OLED": "Show code on OLED",
  "Скинути сполучення": "Reset pairing",
  "Це саморобний аксесуар без сертифікації Apple. За помилки сенсора HomeKit передає стан несправності; деякі версії «Дому» можуть залишати останнє числове значення. Детальну свіжість видно тут.": "This DIY accessory is not certified by Apple. HomeKit reports a fault if the sensor fails. Some versions of Home may still show the last reading. Check this page for fresh data.",
  "Точність починається тут.": "Calibration and accuracy.",
  "Проводь процедури окремо, у стабільних умовах. Результат кожної перевірки з’явиться на цій сторінці.": "Run each procedure separately under stable conditions. Results appear here.",
  "Датчик освітлення": "Light sensor",
  "1. Закрий TEMT6000 та запиши темну точку. 2. Відкрий і встанови звичайне денне освітлення. 3. Запиши світлу точку й збережи. Кожне вимірювання триває 5 секунд.": "1. Cover the TEMT6000 and record the dark point. 2. Uncover it under normal daylight. 3. Record the bright point and save. Each reading takes 5 seconds.",
  "1 · Темна точка": "1 · Dark point",
  "2 · Світла точка": "2 · Bright point",
  "3 · Зберегти": "3 · Save",
  "Чи бачить датчик власну підсвітку?": "Does the sensor pick up its own lights?",
  "Не змінюй освітлення кімнати протягом 21 секунди. Пристрій перевірить вимкнену індикацію, R/G/B, OLED, їх поєднання та повторно вимкнену індикацію. Під час тесту LED може світитися з денною яскравістю.": "Keep the room lighting steady for 21 seconds. The device tests all lights off, R/G/B, the OLED, both together and all lights off again. The LED may reach daytime brightness.",
  "Почати перевірку": "Start test",
  "Ще не виконано": "Not tested yet",
  "Стан": "State",
  "Різниця з темною індикацією": "Change from lights off",
  "Обслуговування SCD40": "SCD40 maintenance",
  "Самоперевірка сенсора": "Sensor self-test",
  "Самоперевірка зупиняє вимірювання приблизно на 10 секунд, після чого вони відновляться.": "The self-test pauses readings for about 10 seconds, then measurements resume.",
  "Примусове калібрування CO₂": "Forced CO₂ calibration",
  "Потрібен відомий еталон, стабільне середовище та щонайменше 3 хвилини безперервної роботи в поточному режимі. Не підставляй довільне значення «свіжого повітря».": "Use a known reference and stable conditions after at least 3 minutes of continuous operation in the current mode. Do not guess a “fresh air” value.",
  "Еталонна концентрація, ppm": "Reference concentration, ppm",
  "Калібрувати за еталоном": "Calibrate against reference",
  "Система й обслуговування.": "System and maintenance.",
  "Діагностика": "Diagnostics",
  "Резервна копія налаштувань": "Settings backup",
  "Копія не містить паролів Wi-Fi, MQTT та сполучення Apple Home. Відновлення перевіряє всі значення перед застосуванням.": "Backups exclude Wi-Fi and MQTT passwords and Apple Home pairing credentials. All values are validated before restoring.",
  "Завантажити JSON": "Download JSON",
  "Відновити з JSON": "Restore from JSON",
  "Оновлення прошивки": "Firmware update",
  "Обери application .bin саме для своєї плати й цього проєкту (не merged/bootloader). Не вимикай живлення. Нова версія має підтвердити працездатність; якщо цього не станеться, завантажувач може повернути попередню версію.": "Choose the application .bin for this board and project. Avoid merged and bootloader images. Keep power connected. If the new firmware fails its startup check, the bootloader may restore the previous version.",
  "Завантажити прошивку": "Upload firmware",
  "Архів і відновлення доступу": "Archive and access recovery",
  "Архів зберігається пакетами раз на 15 хвилин за ввімкненого архівування й синхронізованого часу. Первинне форматування стирає лише архів, не налаштування.": "When archiving is enabled and the clock is synchronized, the device saves history every 15 minutes. Formatting erases only the archive and keeps your settings.",
  "Форматувати архів": "Format archive",
  "Скинути Wi-Fi": "Reset Wi-Fi",
  "Перезапустити": "Restart",
  "Через USB/Serial, 115200 бод:": "Over USB/Serial at 115200 baud,",
  "показує пароль і відкриває мережу налаштування;": "shows the password and opens the setup network,",
  "змінює мережу;": "changes the network and",
  "скидає її.": "resets it.",
  "Події цього запуску": "Events since startup",
  "· Усі дані обробляються локально. Мережевий час використовує NTP; MQTT працює лише за твоїм налаштуванням.": "· All data is processed locally. Network time uses NTP. MQTT runs only when configured.",
  "Яскравість і ніч": "Brightness and night mode",
  "Підсвітка LED": "LED light",
  "Плавна адаптація": "Smooth transitions",
  "LED удень": "Daytime LED",
  "LED уночі": "Nighttime LED",
  "OLED удень": "Daytime OLED",
  "OLED уночі": "Nighttime OLED",
  "Тренд CO₂ стовпчиками замість лінії": "Show CO₂ bars instead of a line",
  "Класичний екран OLED": "Classic OLED layout",
  "Гасити OLED уночі": "Turn off OLED at night",
  "Жест прикривання / відкривання": "Cover / uncover gesture",
  "Крива яскравості": "Brightness curve",
  "Новий екран змінює показник кожні 5 секунд. Класичний показує всі три одночасно. Жести експериментальні й працюють лише при достатньому денному освітленні. Вони змінюють сторінку, але ніколи не скидають налаштування.": "The new layout cycles through readings every 5 seconds. Classic shows all three at once. Experimental gestures work only in sufficient daylight. They change pages and never reset settings.",
  "Пороги й аналітика": "Thresholds and analytics",
  "Поріг попередження, ppm": "Alert threshold, ppm",
  "Безперервне перевищення, секунд": "Time above threshold, seconds",
  "Гістерезис кольорів, ppm": "Color hysteresis, ppm",
  "Ціль провітрювання, ppm": "Ventilation target, ppm",
  "Повільний імпульс попередження вдень": "Slow daytime alert pulse",
  "Економний режим: вимір раз на 30 с": "Eco mode · measure every 30 seconds",
  "Зберігати історію у flash": "Save history to flash",
  "Пороги — твої налаштування індикації. Економний режим змінює період вимірювання та може потребувати іншого температурного offset.": "Thresholds control your indicators. Eco mode changes the sampling interval and may require a different temperature offset.",
  "Точні параметри освітлення": "Advanced light settings",
  "Темна точка ADC": "Dark ADC reading",
  "Світла точка ADC": "Bright ADC reading",
  "Поріг ночі": "Night threshold",
  "Поріг дня": "Day threshold",
  "Зручніше спочатку скористатися майстром у розділі калібрування.": "Try the guided setup under Calibration first.",
  "Домашній Wi-Fi": "Home Wi-Fi",
  "Wi-Fi увімкнено": "Enable Wi-Fi",
  "Макс. потужність Wi-Fi, dBm": "Maximum Wi-Fi power, dBm",
  "Назва мережі (SSID)": "Network name (SSID)",
  "Пароль Wi-Fi": "Wi-Fi password",
  "Часовий пояс POSIX": "POSIX time zone",
  "Якщо Wi-Fi вимкнено, мережа налаштування доступна протягом першої хвилини після запуску та доки до неї підключений телефон. Порожнє поле пароля зберігає поточний пароль. Для переходу на відкриту мережу спочатку скинь Wi-Fi. Після збереження відкрий нову IP-адресу з OLED.": "With Wi-Fi disabled, the setup network is available for the first minute after startup and while a phone is connected. Leave the password blank to keep it. Reset Wi-Fi before joining an open network. After saving, open the new IP address shown on the OLED.",
  "Передавати вимірювання": "Publish readings",
  "Адреса локального брокера": "Local broker address",
  "Порт": "Port",
  "Користувач": "Username",
  "Пароль": "Password",
  "Home Assistant discovery додає CO₂, температуру й вологість. Використовується звичайний MQTT без TLS: призначено для довіреної локальної мережі. Порожнє поле зберігає пароль.": "Home Assistant discovery adds CO₂, temperature and humidity. Plain MQTT without TLS is intended for a trusted local network. Leave the password blank to keep it.",
  "Компенсація SCD40": "SCD40 compensation",
  "Застосовувати ці параметри до сенсора": "Apply these settings to the sensor",
  "Температурний offset, °C": "Temperature offset, °C",
  "Висота над рівнем моря, м": "Altitude, m",
  "Поточний тиск, Па (0 — за висотою)": "Local pressure, Pa (0 uses altitude)",
  "Автокалібрування ASC": "Automatic self-calibration (ASC)",
  "ASC потребує регулярного контакту зі свіжим повітрям. Offset вимірюють у зібраному корпусі після теплової стабілізації. Тиск 70000–120000 Па має бути місцевим, не приведеним до рівня моря. Параметри зберігаються на ESP32 й застосовуються при запуску без зайвих записів EEPROM сенсора.": "ASC needs regular exposure to fresh air. Measure the offset in the assembled enclosure after the temperature stabilizes. Use local pressure between 70000 and 120000 Pa without sea level correction. The ESP32 saves these settings and applies them at startup without unnecessary sensor EEPROM writes.",
  "Мова": "Language",
  "Для вебпанелі та екрана пристрою.": "For the web panel and device display.",
  "Зберегти": "Save",
  "Без змін": "Unchanged",
  "Підсилення R": "R gain",
  "Підсилення G": "G gain",
  "Підсилення B": "B gain"
};
const bindings=[];
function bindLabels(){
  // Bind only interface text, never values entered by the user.
  const main=document.querySelector('main');
  const walker=document.createTreeWalker(main,NodeFilter.SHOW_TEXT);
  for(let node=walker.nextNode();node;node=walker.nextNode()){
    const original=node.data,key=original.trim();
    if(Object.hasOwn(labels,key))bindings.push(()=>node.data=tr(original,original.replace(key,labels[key])));
  }
  for(const attr of ['aria-label','placeholder']){
    for(const el of main.querySelectorAll('['+attr+']')){
      const key=el.getAttribute(attr);
      if(Object.hasOwn(labels,key))bindings.push(()=>el.setAttribute(attr,tr(key,labels[key])));
    }
  }
}
// Refresh the revision only if the rest of the saved settings still match.
// Keep unsaved form inputs intact and retain conflict checks for other edits.
async function syncLanguage(status){
  if(!status.language || status.language===language || $('language').disabled)return;
  setLanguage(status.language);
  const revision=settings._revision;
  try{
    const saved=await api('/api/settings');
    if(revision===settings._revision && Object.keys(saved).every(key=>
        key==='_revision'||JSON.stringify(saved[key])===JSON.stringify(settings[key]))){
      settings._revision=saved._revision;
    }
  }catch{} // A stale revision is rejected by the device on the next save.
}
function setLanguage(value){
  language=value==='en'?'en':'uk';
  document.documentElement.lang=language;
  $('language').value=language;
  for(const apply of bindings)apply();
  localizeBands();
  if(settings){settings.language=language;syncOledMode();}
  drawChart();
}
$('language').onchange=async event=>{
  const select=event.target;
  const value=select.value;
  select.disabled=true;
  try{
    await api('/api/settings',{language:value});
    setLanguage(value);
    if(state)updateStatus({...state,language:value});
    toast(tr('Мову збережено','Language saved'));
  }catch(e){
    select.value=language;
    toast(tr('Не вдалося змінити мову. Онови сторінку й спробуй ще раз.','Could not change language. Reload and try again.'),true);
  }
  finally{select.disabled=false;}
};
const field=(key,label,type='number',min,max,step=1)=>({key,label,type,min,max,step});
const groups=[
 {target:'settings-forms',title:'Яскравість і ніч',fields:[field('led_enabled','Підсвітка LED','checkbox'),field('smooth_light','Плавна адаптація','checkbox'),field('led_day','LED удень', 'range',0,255),field('led_night','LED уночі','range',0,255),field('oled_day','OLED удень','range',0,255),field('oled_night','OLED уночі','range',0,255),field('co2_bars','Тренд CO₂ стовпчиками замість лінії','checkbox'),field('classic_oled','Класичний екран OLED','checkbox'),field('oled_sleep','Гасити OLED уночі','checkbox'),field('gesture','Жест прикривання / відкривання','checkbox'),field('gamma','Крива яскравості', 'number',1,3,.1)],note:'Новий екран змінює показник кожні 5 секунд. Класичний показує всі три одночасно. Жести експериментальні й працюють лише при достатньому денному освітленні. Вони змінюють сторінку, але ніколи не скидають налаштування.'},
 {target:'settings-forms',title:'Пороги й аналітика',fields:[field('alarm_ppm','Поріг попередження, ppm','number',400,10000),field('alarm_seconds','Безперервне перевищення, секунд','number',5,1800),field('co2_hysteresis','Гістерезис кольорів, ppm','number',0,100),field('vent_target','Ціль провітрювання, ppm','number',400,2000),field('alarm_pulse','Повільний імпульс попередження вдень','checkbox'),field('eco','Економний режим: вимір раз на 30 с','checkbox'),field('archive','Зберігати історію у flash','checkbox')],note:'Пороги — твої налаштування індикації. Економний режим змінює період вимірювання та може потребувати іншого температурного offset.'},
 {target:'settings-forms',title:'Точні параметри освітлення',fields:[field('dark_adc','Темна точка ADC','number',0,4094),field('bright_adc','Світла точка ADC','number',1,4095),field('light_low','Поріг ночі','number',.01,.95,.01),field('light_high','Поріг дня','number',.05,.99,.01)],note:'Зручніше спочатку скористатися майстром у розділі калібрування.'},
 {target:'network-forms',title:'Домашній Wi-Fi',fields:[field('wifi_enabled','Wi-Fi увімкнено','checkbox'),field('wifi_tx_dbm','Макс. потужність Wi-Fi, dBm','number',8.5,19.5,0.5),field('ssid','Назва мережі (SSID)','text'),field('wifi_password','Пароль Wi-Fi','password'),field('homekit','Apple Home / HomeKit','checkbox'),field('timezone','Часовий пояс POSIX','text')],note:'Якщо Wi-Fi вимкнено, мережа налаштування доступна протягом першої хвилини після запуску та доки до неї підключений телефон. Порожнє поле пароля зберігає поточний пароль. Для переходу на відкриту мережу спочатку скинь Wi-Fi. Після збереження відкрий нову IP-адресу з OLED.'},
 {target:'network-forms',title:'MQTT / Home Assistant',fields:[field('mqtt_enabled','Передавати вимірювання','checkbox'),field('mqtt_host','Адреса локального брокера','text'),field('mqtt_port','Порт','number',1,65535),field('mqtt_user','Користувач','text'),field('mqtt_password','Пароль','password')],note:'Home Assistant discovery додає CO₂, температуру й вологість. Використовується звичайний MQTT без TLS: призначено для довіреної локальної мережі. Порожнє поле зберігає пароль.'},
 {target:'sensor-form',title:'Компенсація SCD40',fields:[field('sensor_override','Застосовувати ці параметри до сенсора','checkbox'),field('temperature_offset','Температурний offset, °C','number',0,20,.1),field('altitude','Висота над рівнем моря, м','number',0,3000),field('pressure_pa','Поточний тиск, Па (0 — за висотою)','number',0,120000),field('asc','Автокалібрування ASC','checkbox')],note:'ASC потребує регулярного контакту зі свіжим повітрям. Offset вимірюють у зібраному корпусі після теплової стабілізації. Тиск 70000–120000 Па має бути місцевим, не приведеним до рівня моря. Параметри зберігаються на ESP32 й застосовуються при запуску без зайвих записів EEPROM сенсора.'}
];
function toast(message,error=false){$('toast').textContent=message;$('toast').style.background=error?'var(--warn)':'var(--accent)';$('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,6500);}
async function api(path,body){
 const controller=new AbortController(),timer=setTimeout(()=>controller.abort(),7000);
 try{const options={cache:'no-store',signal:controller.signal};
 if(body!==undefined){options.method='POST';options.headers={'Content-Type':'application/json','X-CO2-Request':'1'};if(path==='/api/settings'&&settings)options.headers['X-CO2-Revision']=String(settings._revision);options.body=JSON.stringify(body);}
 const response=await fetch(path,options);let result;
 try{result=await response.json();}catch{throw Error(tr('Пристрій недоступний або відповідь пошкоджена',"Device unavailable or invalid response"));}
 if(!response.ok)throw Error(result.error||`HTTP ${response.status}`);
 if(path==='/api/settings'&&body!==undefined&&settings)settings._revision=result.revision;
 return result;}finally{clearTimeout(timer);}
}
async function action(name,extra={}){try{await api('/api/action',{action:name,...extra});toast(name==='cal_apply'?tr('Калібрування збережено. Онови сторінку перед редагуванням налаштувань.',"Calibration saved. Reload before editing settings."):tr('Команду прийнято',"Command accepted"));await refresh();}catch(e){toast(e.message,true);}}
function showPage(name){document.querySelectorAll('.page').forEach(p=>p.hidden=p.id!==name);document.querySelectorAll('[data-tab]').forEach(b=>b.setAttribute('aria-selected',b.dataset.tab===name));if(name==='overview')drawChart();}
document.querySelectorAll('[data-tab]').forEach(b=>b.onclick=()=>showPage(b.dataset.tab));
function syncOledMode(){
 const classic=settings.classic_oled;
 document.querySelector('[data-screen="0"]').textContent=classic?tr('Основний екран',"Main screen"):tr('Автозміна · 5 с',"Auto · 5 s");
 document.querySelectorAll('[data-screen]').forEach(b=>{if(Number(b.dataset.screen)>=5)b.hidden=classic;});
}
function renderForms(){syncOledMode();for(const group of groups){const form=document.createElement('form');form.className='card';const title=document.createElement('h2');title.textContent=group.title;form.append(title);const grid=document.createElement('div');grid.className='formgrid';for(const f of group.fields){const label=document.createElement('label');if(f.type==='checkbox')label.className='check';const caption=document.createElement('span');caption.textContent=f.label;label.append(caption);const input=document.createElement('input');input.name=f.key;if(f.key==='co2_bars')input.setAttribute('role','switch');input.type=f.type;input.id='setting-'+f.key;if(f.min!==undefined)input.min=f.min;if(f.max!==undefined)input.max=f.max;input.step=f.step;input.autocomplete=f.type==='password'?'new-password':'off';if(f.type==='checkbox')input.checked=settings[f.key];else input.value=f.type==='password'?'':typeof settings[f.key]==='number'?Number(settings[f.key].toFixed(3)):settings[f.key];if(f.type==='password')input.placeholder=tr('Без змін',"Unchanged");label.append(input);if(f.type==='range'){const output=document.createElement('output');output.textContent=input.value;let previewTimer;input.oninput=()=>{output.textContent=input.value;clearTimeout(previewTimer);previewTimer=setTimeout(()=>api('/api/action',{action:'brightness_preview',target:f.key.startsWith('led')?'led':'oled',value:Number(input.value)}).catch(e=>toast(e.message,true)),180);};label.append(output);}grid.append(label);}form.append(grid);const note=document.createElement('p');note.className='help';note.textContent=group.note;form.append(note);const button=document.createElement('button');button.className='primary';button.type='submit';button.textContent=tr('Зберегти',"Save");form.append(button);form.onsubmit=async event=>{event.preventDefault();const patch={};for(const f of group.fields){const input=form.elements[f.key];if(f.type==='password'&&!input.value)continue;const value=f.type==='checkbox'?input.checked:['number','range'].includes(f.type)?Number(input.value):input.value;
 const saved=settings[f.key];
 if(value!==(typeof saved==='number'?Number(saved.toFixed(3)):saved))patch[f.key]=value;
 }
 if(!Object.keys(patch).length){toast(tr('Змін немає',"No changes"));return;}
 button.disabled=true;try{const result=await api('/api/settings',patch);Object.assign(settings,patch);if("co2_bars" in patch){if(state)state.co2_bars=patch.co2_bars;drawChart();}syncOledMode();delete settings.wifi_password;delete settings.mqtt_password;for(const f of group.fields)if(f.type==='password')form.elements[f.key].value='';toast(result.reboot?tr('Збережено. Пристрій перезапускається; адресу дивись на OLED.',"Saved. The device is restarting. Check the OLED for its address."):tr('Збережено',"Saved"));}catch(e){toast(e.message,true);}finally{button.disabled=false;}};$(group.target).append(form);}renderPalette();}
function renderPalette(){
  const levels=['Дуже низький','Низький','Комфортний','Підвищений','Критичний'];
  const englishLevels=['Very low','Low','Comfortable','Elevated','Critical'];
  const starts=[];
  function updateRanges(){
    for(let i=1;i<levels.length;i++){
      const value=$(`threshold-${i-1}`).valueAsNumber;
      const first=Number.isInteger(value)?value+(i===1?0:1):'…';
      starts[i].textContent=i===4?tr('Від ',"From ")+first:first+' –';
    }
  }
  levels.forEach((_,i)=>{
    const row=document.createElement('div');
    row.className='band';
    row.innerHTML=`<strong></strong>
      <input type="color" id="color-${i}">
      <button type="button"></button>
      <div class="band-range"><span></span></div>`;
    row.querySelector('input').value='#'+settings.colors[i].map(v=>v.toString(16).padStart(2,'0')).join('');
    row.querySelector('button').onclick=()=>action('preview',{color:i});
    starts.push(row.querySelector('span'));
    if(i<4){
      const input=document.createElement('input');
      input.type='number';input.min=200;input.max=10000;input.id=`threshold-${i}`;
      input.value=settings.thresholds[i];input.oninput=updateRanges;
      row.querySelector('.band-range').append(input);
    }
    $('bands').append(row);
  });
  localizeBands=()=>{
    document.querySelectorAll('#bands .band').forEach((row,i)=>{
      const name=tr(levels[i],englishLevels[i]);
      row.querySelector('strong').textContent=name;
      row.querySelector('input').setAttribute('aria-label',name+tr(' рівень CO₂, колір',' CO₂ level, color'));
      const button=row.querySelector('button');
      button.textContent=tr('На LED','Preview');
      button.setAttribute('aria-label',tr('На LED, '+name.toLowerCase()+' рівень CO₂','Preview '+name.toLowerCase()+' CO₂ on LED'));
      if(i<4)$('threshold-'+i).setAttribute('aria-label',name+tr(' рівень CO₂, верхня межа в ppm ',' CO₂ level, upper limit in ppm ')+(i?tr('включно','inclusive'):tr('невключно','exclusive')));
    });
    starts[0].textContent=tr('Менше ніж','Less than');
    updateRanges();
  };
  for(let i=0;i<3;i++){
    const label=document.createElement('label');label.textContent=`Підсилення ${['R','G','B'][i]}`;
    const input=document.createElement('input');input.type='number';input.min=0;input.max=255;
    input.id=`gain-${i}`;input.value=settings.gains[i];label.append(input);$('gains').append(label);
  }
}
$('save-palette').onclick=async()=>{const colors=Array.from({length:5},(_,i)=>{const s=$(`color-${i}`).value;return [1,3,5].map(p=>parseInt(s.slice(p,p+2),16));});const thresholds=Array.from({length:4},(_,i)=>Number($(`threshold-${i}`).value));const gains=Array.from({length:3},(_,i)=>Number($(`gain-${i}`).value));try{await api('/api/settings',{colors,thresholds,gains});Object.assign(settings,{colors,thresholds,gains});toast(tr('Палітру збережено',"Palette saved"));}catch(e){toast(e.message,true);}};
function serviceResult(text){
  if(language==='en' || !text)return text;
  return text.replace(/^Not run$/,'Ще не виконано').replace(/^Not started$/,'Ще не розпочато')
    .replace(/^Running\.\.\.$/,'Виконується…').replace(/^Sampling for 5 seconds\.\.\.$/,'Вимірювання протягом 5 секунд…')
    .replace(/^Calibration saved$/,'Калібрування збережено')
    .replace(/^Dark captured/,'Темну точку записано').replace(/^Bright captured/,'Світлу точку записано')
    .replace(/^Self-test passed/,'Самоперевірку пройдено').replace(/^Self-test FAILED/,'Помилка самоперевірки')
    .replace(/^Recalibration FAILED/,'Помилка калібрування').replace(/^Recalibrated: correction/,'Поправка після калібрування')
    .replace(/^Failed: /,'Помилка: ');
}
function exposureText(n){
  if(!n?.seconds)return tr('Ще немає даних.',"No data yet.");
  const duration=t=>t<60?t+tr(' с'," s"):(t>=3600?Math.floor(t/3600)+tr(' год '," h "):'')+Math.floor(t%3600/60)+tr(' хв'," min");
  return tr(
    `Середнє ${n.average} ppm · максимум ${n.peak} ppm. На порозі або вище — ${duration(n.above_seconds)} із ${duration(n.seconds)} спостережень.`,
    `Average ${n.average} ppm · peak ${n.peak} ppm. At or above threshold for ${duration(n.above_seconds)} of ${duration(n.seconds)}.`);
}
function showClimate(s){
  const temperatures=[tr('Холодно','Cold'),tr('Прохолодно','Cool'),tr('Свіжо','Slightly cool'),tr('Нейтрально','Neutral'),tr('Тепло','Warm'),tr('Спекотно','Hot'),tr('Дуже спекотно','Very hot')];
  const humidities=[tr('Дуже сухе повітря','Very dry air'),tr('Сухе повітря','Dry air'),tr('Комфортно','Comfortable'),tr('Помірно волого','Moderately humid'),tr('Волого','Humid'),tr('Дуже волого','Very humid')];
  for(const [key,labels] of [['temperature',temperatures],['humidity',humidities]]){
    const value=s.fresh?s[key]:null,dir=s[key+'_direction'];
    const reading=key==='temperature'?value?.toFixed(1)+' °C':Math.round(value)+' %';
    $(key).textContent=value==null?'—':reading+(dir>0?' ↑':dir<0?' ↓':'');
    $(key+'-feeling').textContent=value==null?'':labels[s[key+'_band']]||'';
  }
}
function updateStatus(s){
 if(s.co2_bars!==undefined&&s.co2_bars!==state?.co2_bars){state=s;drawChart();}
 showClimate(s);
 state=s;$('connection').textContent=s.wifi_connected?tr('Домашній Wi-Fi · на зв’язку',"Home Wi-Fi · connected"):tr('Локальне підключення',"Local connection");$('co2').textContent=s.co2??'—';$('mode').textContent=s.night?tr('Ніч',"Night"):tr('День',"Day");$('advice').textContent=!s.fresh?tr('Немає свіжих даних сенсора',"No fresh sensor readings"):s.suspicious?tr('Незвично низьке CO₂: перевір калібрування',"Unusually low CO₂. Check calibration."):s.alarm?tr('Тривале перевищення твого порога — провітри',"CO₂ has stayed above your threshold. Air out the room."):s.co2>2000?tr('Понад діапазон заявленої точності SCD40',"Above the specified accuracy range of the SCD40"):tr('Вимірювання оновлюються',"Readings are updating");$('advice').classList.toggle('warning',!s.fresh||s.alarm||s.suspicious);$('trend').textContent=s.slope==null?tr('Для тенденції потрібно щонайменше 3 хвилини даних',"Trends need at least 3 minutes of data"):`${s.slope>10?tr('↗ Зростає',"↗ Rising"):s.slope< -10?tr('↘ Знижується',"↘ Falling"):tr('→ Стабільно',"→ Steady")} · ${s.slope>0?'+':''}${Math.round(s.slope)}${tr(" ppm/хв"," ppm/min")}`;
if(s.fresh && s.alarm_eta_min>0)$('trend').textContent+=tr(
  ` · До порога ${s.alarm_target} ppm приблизно ${s.alarm_eta_min} хв`,
  ` · About ${s.alarm_eta_min} min to reach ${s.alarm_target} ppm`);
const n=s.night_stats;
$('night-title').textContent=s.night_active?tr('Цієї ночі',"Tonight"):tr('Ранковий звіт',"Morning report");
$('night-summary').textContent=n.seconds?exposureText(n):tr('Дані з’являться після роботи в нічному режимі.',"Data will appear after night mode has been active.");
$('long-stats').hidden=!s.lifetime?.seconds;
if(s.lifetime?.seconds){
  $('lifetime').textContent=exposureText(s.lifetime);
  $('recent-title').textContent=tr('Завершені ночі · ',"Completed nights · ")+(s.recent_nights?.count||0)+tr(' із 7'," of 7");
  $('recent').textContent=exposureText(s.recent_nights);
}
const v=s.vent;
$('vent-summary').textContent=v.active||v.done?`${v.active?tr('Триває',"In progress"):tr('Завершено',"Finished")}: ${v.start} → ${v.current}${tr(" ppm за "," ppm in ")}${Math.floor(v.seconds/60)}${tr(" хв"," min")}${!s.fresh&&v.active?tr(' · очікуємо сенсор'," · waiting for sensor"):''}.`:tr('Почни сесію перед відкриванням вікна.',"Start a session before opening the window.");
if(s.fresh && v.active && v.eta_min>0)$('vent-summary').textContent+=tr(
  ` До завершення приблизно ${v.eta_min} хв.`,` About ${v.eta_min} min remaining.`);
$('vent-start').disabled=!s.fresh||v.active;$('vent-stop').disabled=!v.active;$('led-toggle').textContent=s.led_enabled?tr('Вимкнути LED',"Turn LED off"):tr('Увімкнути LED',"Turn LED on");$('hk-state').textContent=!s.homekit_enabled?tr('Вимкнено / Wi-Fi не задано',"Disabled / Wi-Fi not configured"):s.homekit_paired?tr('Сполучено',"Paired"):tr('Готовий до сполучення',"Ready to pair");$('pairing-code').textContent=s.pairing_code.replace(/^(...)(..)(...)$/,'$1-$2-$3');$('cal-result').textContent=serviceResult(s.calibration.result);$('cal-values').textContent=`${tr("ADC зараз ","Current ADC ")}${s.adc}${tr(" · фільтр "," · filtered ")}${s.filtered_adc.toFixed(1)}${tr(". Темна: ",". Dark: ")}${s.calibration.dark.toFixed(1)} ± ${s.calibration.dark_noise.toFixed(1)}${tr("; світла: ","; bright: ")}${s.calibration.bright.toFixed(1)} ± ${s.calibration.bright_noise.toFixed(1)}.`;$('sensor-result').textContent=serviceResult(s.sensor_result);$('sensor-info').textContent=`${tr("Серійний номер ","Serial number ")}${s.sensor_serial} · offset ${s.sensor_offset.toFixed(1)}${tr(" °C · висота "," °C · altitude ")}${s.sensor_altitude}${tr(" м · ASC "," m · ASC ")}${s.sensor_asc?tr('увімкнено',"on"):tr('вимкнено',"off")}`;const o=s.optical;$('optical-state').textContent=o.active?`${tr("Етап ","Step ")}${o.stage+1}${tr(" із 7…"," of 7…")}`:o.stage>=7?tr('Завершено. Порівняй першу й останню темні точки: їх різниця може означати зміну зовнішнього світла.',"Done. Compare the first and last dark readings. A difference may indicate a change in ambient light."):tr('Ще не виконано',"Not tested yet");$('optical-results').replaceChildren();[tr('Вимкнено',"Off"),tr('Червоний',"Red"),tr('Зелений',"Green"),tr('Синій',"Blue"),'OLED',tr('Разом',"Combined"),tr('Знову вимкнено',"Off again")].forEach((name,i)=>{const tr=document.createElement('tr');[name,o.levels[i].toFixed(1),(o.levels[i]-o.levels[0]).toFixed(1)].forEach(t=>{const td=document.createElement('td');td.textContent=t;tr.append(td);});$('optical-results').append(tr);});$('diagnostics').textContent=[`${tr("Версія: ","Version: ")}${s.version} · ${s.device_id}`,`${tr("Чип: ","Chip: ")}${s.chip} · flash ${(s.flash_bytes/1048576).toFixed(1)} MiB`,`${tr("Час роботи: ","Uptime: ")}${Math.floor(s.uptime_seconds/60)}${tr(" хв · NTP: "," min · NTP: ")}${s.epoch?tr('синхронізовано',"synchronized"):tr('час не встановлено',"time not set")}`,`IP: ${s.ip} · MQTT: ${s.mqtt_connected?tr('підключений',"connected"):tr('відключений',"disconnected")}`,`${tr("Вільна RAM: ","Free RAM: ")}${s.heap_free}${tr(" B · мінімум: "," B · minimum: ")}${s.heap_min} B`,`${tr("Сенсор: помилок ","Sensor errors: ")}${s.sensor_errors}${tr(", відновлень ",", recoveries: ")}${s.sensor_restarts}`,`${tr("Файлова система: ","File system: ")}${s.filesystem?tr('готова',"ready"):tr('не змонтована',"not mounted")}${tr(" · архів "," · archive ")}${s.archive_enabled?tr('увімкнений',"enabled"):tr('вимкнений',"disabled")}`,`${tr("Причина перезапуску: ","Reset reason: ")}${s.reset_reason}`,s.last_network_error].filter(Boolean).join('\n');$('events').textContent=s.events.map(e=>`[${e.seconds}${tr(" с] "," s] ")}${e.message}`).join('\n')||tr('Подій ще немає',"No events yet");$('version').textContent=s.version;}
let historyCursor=null;
async function syncHistory(s){
  const prev=historyCursor;
  const tracked=[s.boot_id,s.history_generation,s.history_seq,s.history_count].every(Number.isInteger);
  const same=tracked && prev && prev.boot_id===s.boot_id && prev.history_generation===s.history_generation;
  if(same && prev.history_seq===s.history_seq && records.length===s.history_count)return;
  historyCursor=null;
  if(same && s.history_seq===prev.history_seq+1 && s.history_count===Math.min(records.length+1,1440)){
    const delta=await api(`/api/history?cursor=${prev.boot_id}:${prev.history_generation}:${prev.history_seq}`).catch(()=>null);
    if(Array.isArray(delta) && delta.length===1 && delta[0]?.length===6){
      records=records.concat(delta).slice(-1440);
      historyCursor=s;
      return;
    }
  }
  const full=await api(tracked?`/api/history?snapshot=${s.boot_id}:${s.history_generation}:${s.history_seq}`:'/api/history');
  if(!Array.isArray(full) || !full.every(r=>Array.isArray(r) && r.length===6))throw Error(tr('Некоректна історія',"Invalid history"));
  records=full;
  if(tracked && full.length===s.history_count)historyCursor=s;
}
async function refresh(){
  if(uploading||refreshing)return;
  refreshing=true;
  try{
    try{
      const before=language;
      const status=await api('/api/status');
      // Ignore a response that predates a successful language change.
      if(before!==language)return;
      const sync=syncLanguage(status);
      updateStatus(status);
      await sync;
    }
    catch(e){historyCursor=null;$('connection').textContent=tr('Немає зв’язку · повторюємо',"Offline · retrying");$('co2').textContent='—';showClimate({});$('advice').textContent=tr('З’єднання втрачено. Перевір Wi-Fi та адресу на OLED.',"Connection lost. Check Wi-Fi and the address on the OLED.");$('trend').textContent='';$('vent-summary').textContent=tr('Немає зв’язку',"Offline");$('vent-start').disabled=true;return;}
    if(Date.now()-historyAt>30000){
      historyAt=Date.now();
      try{
        await syncHistory(state);
        drawChart();
        $('history-error').hidden=true;
      }catch(e){$('history-error').hidden=false;}
    }
  }finally{refreshing=false;}
}
function drawChart(){const canvas=$('chart');if(!canvas.clientWidth)return;const style=getComputedStyle(canvas),muted=style.getPropertyValue('--muted'),line=style.getPropertyValue('--line'),accent=style.getPropertyValue('--accent');const dpr=window.devicePixelRatio||1,w=canvas.clientWidth,h=canvas.clientHeight;canvas.width=w*dpr;canvas.height=h*dpr;const c=canvas.getContext('2d');c.scale(dpr,dpr);const data=records.slice(-windowSize),valid=data.filter(r=>r[2]!=null);c.font='11px system-ui';c.fillStyle=muted;if(!valid.length){c.fillText(tr('Перша точка з’явиться приблизно через хвилину.',"The first point will appear in about a minute."),20,h/2);$('chart-info').textContent=tr('Історія накопичується щохвилини',"History updates every minute");return;}const min=Math.max(0,Math.floor(Math.min(...valid.map(r=>r[2]))/100)*100-100),max=Math.max(min+200,Math.ceil(Math.max(...valid.map(r=>r[2]))/100)*100+100),left=44,right=w-12,top=10,bottom=h-30;for(let i=0;i<=4;i++){const y=top+(bottom-top)*i/4;c.strokeStyle=line;c.beginPath();c.moveTo(left,y);c.lineTo(right,y);c.stroke();c.fillStyle=muted;c.fillText(Math.round(max-(max-min)*i/4),0,y+4);}
if(state?.co2_bars??settings?.co2_bars){
  const bars=Math.min(data.length,Math.floor((right-left)/4)),step=(right-left)/bars;
  c.fillStyle=accent;
  for(let b=0;b<bars;b++){
    let peak=null;
    for(let i=Math.floor(b*data.length/bars);i<Math.floor((b+1)*data.length/bars);i++){
      const ppm=data[i][2];
      if(ppm!=null)peak=Math.max(peak,ppm);
    }
    if(peak==null)continue;
    const height=(peak-min)/(max-min)*(bottom-top),width=Math.min(18,step-1);
    c.fillRect(left+(b+.5)*step-width/2,bottom-height,width,height);
  }
}else{
c.strokeStyle=accent;c.lineWidth=2;c.beginPath();let drawing=false;data.forEach((r,i)=>{if(r[2]==null){drawing=false;return;}const x=left+(right-left)*i/Math.max(1,data.length-1),y=bottom-(r[2]-min)/(max-min)*(bottom-top);if(drawing)c.lineTo(x,y);else c.moveTo(x,y);drawing=true;});c.stroke();if(data.length===1){c.fillStyle=accent;c.beginPath();c.arc(left,bottom-(data[0][2]-min)/(max-min)*(bottom-top),3,0,Math.PI*2);c.fill();}}const label=r=>r[0]?new Date(r[0]*1000).toLocaleTimeString(tr('uk-UA','en-GB'),{hour:'2-digit',minute:'2-digit'}):`${r[1]}${tr(" хв від старту"," min since startup")}`;c.fillStyle=muted;c.fillText(label(data[0]),left,h-8);const end=label(data[data.length-1]);c.fillText(end,right-c.measureText(end).width,h-8);$('chart-info').textContent=`${valid.length}${tr(" хв із даними · мін "," min with data · min ")}${Math.min(...valid.map(r=>r[2]))}${tr(" / макс "," / max ")}${Math.max(...valid.map(r=>r[2]))}${tr(" ppm · прогалини не з’єднуються"," ppm · gaps are left blank")}`;}
$('hour').onclick=()=>{windowSize=60;$('hour').className='primary';$('day').className='';drawChart();};$('day').onclick=()=>{windowSize=1440;$('day').className='primary';$('hour').className='';drawChart();};window.addEventListener('resize',drawChart);
document.querySelectorAll('[data-screen]').forEach(b=>b.onclick=()=>action('screen',{page:Number(b.dataset.screen)}));document.querySelectorAll('[data-action]').forEach(b=>b.onclick=()=>action(b.dataset.action));$('vent-start').onclick=()=>action('vent_start');$('vent-stop').onclick=()=>action('vent_stop');$('led-toggle').onclick=async()=>{if(!state)return;try{const enabled=!state.led_enabled;
 await api('/api/settings',{led_enabled:enabled});
 if(settings)settings.led_enabled=enabled;
 const checkbox=$('setting-led_enabled');
 if(checkbox)checkbox.checked=enabled;
 await refresh();}catch(e){toast(e.message,true);}};
$('optical-start').onclick=()=>{if(confirm(tr('Протягом 21 секунди індикація змінюватиметься, зокрема з денною яскравістю. Почати?',"The lights will change for 21 seconds and may reach daytime brightness. Start?")))action('optical_test');};$('hk-show').onclick=()=>action('homekit_pair');$('hk-reset').onclick=()=>{if(confirm(tr('Видалити сполучення Apple Home? Потім потрібно видалити старий аксесуар у «Домі» й додати його знову.',"Reset Apple Home pairing? Remove the old accessory in Home and add it again afterwards.")))action('homekit_reset',{confirm:'UNPAIR'});};$('frc-start').onclick=()=>{const reference=Number($('frc-reference').value);if(reference<400||reference>2000){toast(tr('Вкажи відомий еталон 400–2000 ppm',"Enter a known reference of 400–2000 ppm"),true);return;}if(confirm(`${tr("Виконати калібрування за еталоном ","Calibrate using a reference of ")}${reference}${tr(" ppm? Сенсор має бути у стабільному еталонному середовищі."," ppm? Keep the sensor in a stable reference environment.")}`))action('recalibrate',{reference,confirm:'REFERENCE'});};$('format').onclick=()=>{if(confirm(tr('Стерти весь архів у flash та створити файлову систему?',"Erase the entire flash archive and create a file system?")))action('archive_format',{confirm:'FORMAT ARCHIVE'});};$('wifi-reset').onclick=()=>{if(confirm(tr('Скинути домашній Wi-Fi й повернути пристрій у мережу налаштування?',"Reset home Wi-Fi and return to the setup network?")))action('wifi_reset',{confirm:'RESET WIFI'});};
$('restore').onclick=()=>$('restore-file').click();$('restore-file').onchange=async()=>{const file=$('restore-file').files[0];if(!file)return;try{if(file.size>8192)throw Error(tr('Файл налаштувань завеликий',"Settings file too large"));const data=JSON.parse(await file.text());if(!confirm(tr('Замінити параметри значеннями з цієї копії?',"Replace settings with this backup?")))return;const result=await api('/api/settings',data);if(result.reboot){
  document.querySelectorAll('form input,form button,#language,#palette input,#save-palette,#led-toggle,#restore').forEach(el=>el.disabled=true);
  $('restore').textContent=tr('Відновлено. Після перезапуску онови сторінку.',"Restored. Reload the page after restart.");
  toast($('restore').textContent);
}else location.reload();}catch(e){toast(e.message,true);}finally{$('restore-file').value='';}};
$('firmware-upload').onclick=()=>{const file=$('firmware-file').files[0];if(!file){toast(tr('Обери application .bin',"Select the application .bin"),true);return;}if(!confirm(tr('Завантажити прошивку й перезапустити пристрій?',"Upload firmware and restart the device?")))return;uploading=true;$('firmware-upload').disabled=true;$('upload-progress').hidden=false;const xhr=new XMLHttpRequest();xhr.open('POST','/api/update');xhr.setRequestHeader('X-CO2-Request','1');xhr.upload.onprogress=e=>{if(e.lengthComputable){$('upload-progress').value=100*e.loaded/e.total;$('upload-state').textContent=`${tr("Передавання: ","Uploading: ")}${Math.round(100*e.loaded/e.total)}%`;}};xhr.onload=()=>{uploading=false;$('firmware-upload').disabled=false;let data={};try{data=JSON.parse(xhr.responseText);}catch{}$('upload-state').textContent=xhr.status===200?tr('Образ прийнято. Пристрій перезапускається; перевірка працездатності триває до 3 хвилин.',"Image accepted. Restarting the device. Startup checks may take up to 3 minutes."):data.error||tr('Оновлення відхилено',"Update rejected");};xhr.onerror=()=>{uploading=false;$('firmware-upload').disabled=false;$('upload-state').textContent=tr('З’єднання втрачено. Перевір пристрій перед повторною спробою.',"Connection lost. Check the device before retrying.");};const body=new FormData();body.append('firmware',file);xhr.send(body);};
(async()=>{try{settings=await api('/api/settings');renderForms();bindLabels();setLanguage(settings.language);$('language').disabled=false;}catch(e){toast(e.message,true);}await refresh();setInterval(refresh,3000);})();
</script></body></html>)CO2HTML";
