// Check navigation labels, step changes and reduced motion in the embedded pages.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { chromium } = require(process.env.PLAYWRIGHT_MODULE || 'playwright');
const source = fs.readFileSync(path.join(__dirname, '../station/src/web_pages.cpp'), 'utf8');
const pages = Object.fromEntries([...source.matchAll(/const char k(\w+)Page\[\].*?R"WCH\((.*?)\)WCH";/gs)]
  .map(match => [match[1], match[2]]));
pages.Ota = fs.readFileSync(path.join(__dirname, '../station/include/ota_page.h'), 'utf8')
  .match(/R"HTML\((.*?)\)HTML"/s)[1];
const widths = [320,375,390,480,560,600,720,721,740,759,760,761,768,800,860,900,1024,1440,2560,3840];
const sensor = {mac:'02:00:00:00:00:11', name:'Climate', provisioned:true, online:true,
  seen:true, pcbVersion:4, sensorType:1, configuredSensorType:1, capabilities:23, sleepSeconds:600,
  temperature:21, humidity:47, pressure:1010, batteryMv:3900, revision:1, appliedRevision:1};
async function checkAnimation(page, selector, reduce) {
  const result = await page.locator(selector).evaluate(el => {
    const css = getComputedStyle(el);
    return [css.animationName, parseFloat(css.animationDuration)];
  });
  assert.equal(result[0] !== 'none' && result[1] > 0, !reduce, selector);
}
(async () => {
  const browser = await chromium.launch({headless:true,
    ...(process.env.PLAYWRIGHT_CHANNEL ? {channel:process.env.PLAYWRIGHT_CHANNEL} : {})});
  try {
    const page = await browser.newPage();
    const errors = [];
    page.on('pageerror', e => errors.push(e.message));
    await page.route('http://station.test/**', route => {
      const key = new URL(route.request().url()).pathname.slice(1);
      if (Object.hasOwn(pages,key)) return route.fulfill({contentType:'text/html', body:pages[key]});
      const data = key === 'api/config' ? {csrfToken:'fixture',defaultSleepSeconds:600,
        adminPasswordSet:true,thingSpeakChannels:[],dashboard:{}}
        : key === 'api/status' ? {sensors:[sensor],wifi:{connected:true},cloud:{}}
        : {available:true,nodes:[],sessions:[],success:true};
      return route.fulfill({json:data});
    });
    for (const key of ['Dashboard','Ota','Login','SetupWizard']) {
      await page.goto('http://station.test/'+key);
      if (key === 'Dashboard') await page.waitForSelector('.sensorSummary');
      if (key === 'Ota') await page.waitForSelector('#logoutLink');
      for (const width of widths) {
        await page.setViewportSize({width,height:width>=560 && width<901 ? 360 : 900});
        const problem = await page.evaluate(() => {
          if (document.documentElement.scrollWidth > innerWidth) return 'horizontal overflow';
          const links = [...document.querySelectorAll('.top .nav :is(button,a)')];
          for (const link of links) {
            const label = link.querySelector('span');
            if (!label?.offsetWidth || !label.innerText.trim()) return 'missing '+link.ariaLabel;
            const r = label.getBoundingClientRect();
            const parent = link.getBoundingClientRect();
            if (r.left < parent.left-1 || r.right > parent.right+1) return 'clipped '+label.innerText;
          }
          return '';
        });
        assert.equal(problem,'',key+' at '+width+'px: '+problem);
      }
      for (const reduce of [false,true]) {
        await page.emulateMedia({reducedMotion:reduce?'reduce':'no-preference',colorScheme:reduce?'dark':'light'});
        await page.setViewportSize({width:375,height:650});
        if (key === 'Dashboard') {
          await page.locator('.sensorName').click();
          await page.locator('.sensorActions button').click();
          await checkAnimation(page,'.wizardStep.on',reduce);
          assert(await page.locator('main').evaluate(el=>el.inert));
          await page.keyboard.press('Escape');
          assert(await page.locator('#sensorModal').isHidden());
          assert(await page.locator('.sensorActions button').evaluate(el=>document.activeElement===el));
          await page.locator('#sensorDetailBack button').click();
          await page.click('[data-view="settings"]');
          for (const tab of await page.locator('.prefsNav button').all()) {
            await tab.click();
            assert.equal(await page.locator('#settings .settingsCard:visible,#settings .dangerCard:visible').count(),1);
          }
          await page.click('[data-view="overview"]');
        } else if (key === 'SetupWizard') {
          await page.click('#next');
          await checkAnimation(page,'.step.on',reduce);
          await page.click('#back');
        } else if (key === 'Ota') {
          const duration = await page.locator('#progress').evaluate(el=>parseFloat(getComputedStyle(el).transitionDuration));
          assert.equal(duration>0,!reduce);
        }
      }
    }
    assert.deepEqual(errors,[]);
    console.log('Navigation, dialogs and motion preferences passed at '+widths.length+' viewport widths.');
  } finally { await browser.close(); }
})().catch(err=>{console.error(err);process.exitCode=1;});

