const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { launchBrowser } = require('./browser_test_runtime');

const root = path.resolve(__dirname, '..');
const html = fs.readFileSync(process.env.DASHBOARD_HTML_PATH || path.join(root, 'dashboard_source.html'));

const profile = {
  ok: true,
  nvsError: false,
  profile: 4,
  topology: 3,
  turn: 0,
  topologyName: 'Party + Chassis',
  canA: 'PARTY',
  canB: 'CHASSIS',
  canADetectedRole: 1,
  canBDetectedRole: 3,
  canADetectedRoleName: 'PARTY',
  canBDetectedRoleName: 'CHASSIS',
  modeHBusReady: true,
  modeHBusMismatchReason: 'NONE',
  chassisFeaturesReady: true,
  nagTorqueSupported: true,
  bodyControlsSupported: false,
  preheatSupported: false,
};

const nagConfig = {
  enabled: true,
  mode: 7,
  humanVariant: 3,
};

const driverMonitoring = {
  enabled: false,
  supported: true,
  active: false,
};

const isaSuppression = {
  enabled: false,
  supported: true,
  active: false,
};

const features = { lab: true };

const homeSnapshot = {
  fast: {
    nag: { torque: 0.03, handsOnState: 4, apActive: true, canAState: 1 },
    ap: { noaActive: true, dasStateValid: true, dasState: 5, displayStateValid: true, displayState: 5, canReinitializing: false },
    summon: { canState: 1, canStateName: 'RUNNING' },
    cantraffic: {
      mcpTrafficSeen: true,
      mcpTrafficOnline: true,
      mcpTrafficAgeMs: 18,
      twaiTrafficSeen: true,
      twaiTrafficOnline: true,
      twaiTrafficAgeMs: 22,
    },
  },
};

const requests = [];
async function waitForRequest(expected, timeoutMs = 2000) {
  const deadline = Date.now() + timeoutMs;
  while (Date.now() < deadline) {
    if (requests.some(request => request === expected)) return;
    await new Promise(resolve => setTimeout(resolve, 20));
  }
  assert.fail(`request not observed: ${expected}`);
}
const testOrigin = 'http://t2can.test';

function json(value, status = 200) {
  return {
    status,
    contentType: 'application/json',
    headers: { 'Cache-Control': 'no-store' },
    body: JSON.stringify(value),
  };
}

async function installDashboardRoutes(page) {
  await page.route(`${testOrigin}/**`, async route => {
  const request = route.request();
  const url = new URL(request.url());
  requests.push(`${request.method()} ${url.pathname}${url.search}`);
  if (url.pathname === '/') {
    return route.fulfill({
      status: 200,
      contentType: 'text/html; charset=utf-8',
      headers: { 'Cache-Control': 'no-store' },
      body: html,
    });
  }
  let response;
  if (url.pathname === '/api/profile/status') response = json(profile);
  else if (url.pathname === '/api/features/status') response = json(features);
  if (url.pathname === '/api/nag/config') {
    response = json(nagConfig);
  } else if (url.pathname === '/api/nag/update') {
    if (url.searchParams.has('enabled')) nagConfig.enabled = url.searchParams.get('enabled') === '1';
    response = json(nagConfig);
  } else if (url.pathname === '/api/driver-monitoring/config') {
    if (url.searchParams.has('enabled')) driverMonitoring.enabled = url.searchParams.get('enabled') === '1';
    response = json(driverMonitoring);
  } else if (url.pathname === '/api/isa-suppression/config') {
    if (url.searchParams.has('enabled')) isaSuppression.enabled = url.searchParams.get('enabled') === '1';
    isaSuppression.active = isaSuppression.enabled;
    response = json(isaSuppression);
  }
  else if (url.pathname === '/api/snapshot') {
    const groups = url.searchParams.get('groups');
    if (groups === 'home-fast') response = json(homeSnapshot);
    else if (groups === 'lab-lite') {
      response = json({
        alc: { alcValid: true, alcRaw: 8, alcAgeMs: 10, lane239Valid: false },
        dmsNag: {},
      });
    } else if (groups === 'settings-lite') {
      response = json({
        system: { fwVersion: '3.8.4' },
      });
    }
  }
  return route.fulfill(response || json({}));
  });
}


// Use Chromium's input pipeline: dispatchEvent cannot reproduce backdrop retargeting.
async function verifyTouchSelect(page, selector, fallback = false) {
  const cdp = await page.context().newCDPSession(page);
  const shown = () => page.locator('#selectSheet').evaluate(el => el.classList.contains('show'));
  const center = async target => {
    const box = await (typeof target === 'string' ? page.locator(target).first() : target).boundingBox();
    assert(box, `missing touch target ${target}`);
    return { x: box.x + box.width / 2, y: box.y + box.height / 2 };
  };
  const touch = async (target, hold = 30) => {
    const point = await center(target);
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [point] });
    await page.waitForTimeout(hold);
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
    await page.waitForTimeout(300);
  };
  try {
    await page.waitForTimeout(300);
    for (const hold of [30, 100, 700]) {
      await touch(selector, hold);
      assert.equal(await shown(), true, `${fallback ? 'fallback' : 'pointer'} ${selector} ${hold}ms touch dismissed opening sheet`);
      // A new independent touch outside the sheet must still dismiss it.
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ x: 5, y: 100 }] });
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
      await page.waitForTimeout(300);
      assert.equal(await shown(), false, 'independent backdrop touch did not close sheet');
    }
    const point = await center(selector);
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [point] });
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchCancel', touchPoints: [] });
    await page.waitForTimeout(300);
    assert.equal(await shown(), false, 'cancelled touch opened sheet');
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [point] });
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x: point.x, y: point.y + 40 }] });
    await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
    await page.waitForTimeout(300);
    assert.equal(await shown(), false, 'drag gesture opened sheet');

    // Real option taps must emit one change, while choosing the current value emits none.
    const original = await page.locator(selector).evaluate(el => ({ value: el.value, label: el.selectedOptions[0].textContent.trim() }));
    await page.locator(selector).evaluate(el => {
      window.__touchChangeCount = 0;
      window.__touchChangeListener = () => window.__touchChangeCount++;
      el.addEventListener('change', window.__touchChangeListener);
    });
    await touch(selector);
    await touch('#selectSheet .selectChoice[aria-selected="true"]');
    assert.equal(await shown(), false);
    assert.equal(await page.evaluate(() => window.__touchChangeCount), 0);
    await touch(selector);
    await touch('#selectSheet .selectChoice[aria-selected="false"]');
    assert.equal(await shown(), false);
    assert.equal(await page.evaluate(() => window.__touchChangeCount), 1);
    assert.notEqual(await page.locator(selector).inputValue(), original.value);
    await touch(selector);
    await touch(page.locator('#selectSheet').getByRole('option', { name: original.label, exact: true }));
    assert.equal(await page.locator(selector).inputValue(), original.value);
    assert.equal(await page.evaluate(() => window.__touchChangeCount), 2);
    await page.locator(selector).evaluate(el => el.removeEventListener('change', window.__touchChangeListener));
    if (!fallback) {
      await page.locator(selector).click();
      assert.equal(await shown(), true, 'mouse click did not open sheet');
      await page.locator('#selectSheetCancel').click();
      assert.equal(await shown(), false);
    }
    assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0, 'touch/mouse activation focused native select');
    for (const key of ['Enter', ' ', 'ArrowDown', 'ArrowUp']) {
      await page.locator(selector).press(key);
      assert.equal(await shown(), true, `keyboard ${key} did not open sheet`);
      await page.keyboard.press('Escape');
      assert.equal(await shown(), false);
    }
    await page.locator(selector).evaluate(el => el.disabled = true);
    await touch(selector);
    assert.equal(await shown(), false, 'disabled select opened sheet');
    await page.locator(selector).evaluate(el => el.disabled = false);
    if (fallback) {
      // Moving out and back must remain cancelled, rather than inspecting end distance only.
      const point = await center(selector);
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [point] });
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [{ x: point.x, y: point.y + 40 }] });
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchMove', touchPoints: [point] });
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
      await page.waitForTimeout(300);
      assert.equal(await shown(), false, 'out-and-back drag opened sheet');
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchStart', touchPoints: [{ ...point, id: 1 }, { x: point.x - 20, y: point.y, id: 2 }] });
      await cdp.send('Input.dispatchTouchEvent', { type: 'touchEnd', touchPoints: [] });
      await page.waitForTimeout(300);
      assert.equal(await shown(), false, 'multi-touch opened sheet');
    }
    // Test-only native focus tracking excludes our explicit keyboard focus above.
    await page.evaluate(() => window.__nativeSelectFocusCalls = 0);
    await touch(selector);
    await touch('#selectSheetCancel');
    assert.equal(await shown(), false, 'cancel button touch did not close sheet');
  } finally {
    await cdp.detach();
  }
}

async function main() {
  const browser = await launchBrowser();
  try {
    const page = await browser.newPage({ viewport: { width: 390, height: 844 }, hasTouch: true, isMobile: true });
    await installDashboardRoutes(page);
    await page.addInitScript(() => {
      const nativeSelectFocus = HTMLSelectElement.prototype.focus;
      window.__nativeSelectFocusCalls = 0;
      HTMLSelectElement.prototype.focus = function (...args) {
        window.__nativeSelectFocusCalls += 1;
        return nativeSelectFocus.apply(this, args);
      };
    });
    const pageErrors = [];
    page.on('pageerror', error => pageErrors.push(error.message));
    await page.goto(`${testOrigin}/`, { waitUntil: 'domcontentloaded' });

    await page.waitForFunction(() => document.body.dataset.ap === 'NOA');
    const viewportContract = await page.evaluate(() => {
      const meta = document.querySelector('meta[name="viewport"]')?.content || '';
      const gesture = new Event('gesturestart', { bubbles: true, cancelable: true });
      window.dispatchEvent(gesture);
      const htmlStyle = getComputedStyle(document.documentElement);
      const bodyStyle = getComputedStyle(document.body);
      const scrollbarStyle = getComputedStyle(document.documentElement, '::-webkit-scrollbar');
      return {
        meta,
        gesturePrevented: gesture.defaultPrevented,
        htmlOverflowX: htmlStyle.overflowX,
        bodyOverflowX: bodyStyle.overflowX,
        scrollbarDisplay: scrollbarStyle.display,
      };
    });
    assert.match(viewportContract.meta, /maximum-scale=1/);
    assert.match(viewportContract.meta, /user-scalable=no/);
    assert.equal(viewportContract.gesturePrevented, true);
    assert(['hidden', 'clip'].includes(viewportContract.htmlOverflowX));
    assert(['hidden', 'clip'].includes(viewportContract.bodyOverflowX));
    assert.equal(viewportContract.scrollbarDisplay, 'none');
    assert.equal(await page.locator('#apMode').textContent(), 'Navigating');
    assert.equal(await page.locator('#apModeSub').textContent(), 'Navigate on Autopilot is active.');
    assert.equal(await page.locator('.logo').textContent(), 'TESLA UNLOCK');
    assert.equal(await page.locator('#homeNagSignalLabel').textContent(), 'Stock torque Nm');
    assert.equal(await page.locator('#torque').textContent(), '+0.03');
    // Party + Chassis detected: Mode H ready, Nag tile visible, no mismatch banner.
    assert.equal(await page.locator('#nagQuickTile').isVisible(), true);
    assert.equal(await page.locator('#homeQuickStrip').isVisible(), true);
    assert.equal(await page.locator('#homeModeHWarn').isVisible(), false);
    assert.equal(await page.locator('#homeLiveDetails').count(), 0);
    assert.equal(await page.locator('label select').count(), 0);
    assert(!requests.some(request => request.includes('live=1')));

    if (process.env.DASHBOARD_SCREENSHOT_DIR) await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'home.png'), fullPage: true });

    const headerLeftBeforeSettings = await page.locator('.globaltop').evaluate(element => element.getBoundingClientRect().left);
    const settingsTransition = await page.evaluate(async () => {
      let maxScrollWidth = 0;
      let maxHeaderDelta = 0;
      let maxPageOffset = 0;
      let minPageOpacity = 1;
      let sawPageAnimation = false;
      const startLeft = document.querySelector('.globaltop').getBoundingClientRect().left;
      // Start observation in the click's browser task: a separate Playwright
      // round trip can miss the entire 200 ms animation under build/CI load.
      document.querySelector('.navbtn[data-page="settings"]').click();
      for (let i = 0; i < 20; i += 1) {
        if (i > 0) await new Promise(resolve => requestAnimationFrame(resolve));
        const activePage = document.querySelector('.page.active');
        const pageStyle = getComputedStyle(activePage);
        const matrix = pageStyle.transform === 'none' ? null : new DOMMatrixReadOnly(pageStyle.transform);
        maxPageOffset = Math.max(maxPageOffset, Math.abs(matrix?.m41 || 0));
        minPageOpacity = Math.min(minPageOpacity, Number(pageStyle.opacity));
        sawPageAnimation ||= activePage.getAnimations().some(animation => animation.playState === 'running');
        maxScrollWidth = Math.max(maxScrollWidth, document.documentElement.scrollWidth, document.body.scrollWidth);
        maxHeaderDelta = Math.max(maxHeaderDelta,
          Math.abs(document.querySelector('.globaltop').getBoundingClientRect().left - startLeft));
      }
      return { maxScrollWidth, maxHeaderDelta, maxPageOffset, minPageOpacity, sawPageAnimation, viewportWidth: innerWidth };
    });
    assert.equal(settingsTransition.sawPageAnimation, true, 'main page navigation has no running transition');
    assert(settingsTransition.maxPageOffset > 0.5, 'main page navigation has no visible slide movement');
    assert(settingsTransition.minPageOpacity < 0.99, 'main page navigation has no visible fade');
    assert(settingsTransition.maxScrollWidth <= settingsTransition.viewportWidth,
      `page transition creates horizontal overflow: ${settingsTransition.maxScrollWidth} > ${settingsTransition.viewportWidth}`);
    assert(settingsTransition.maxHeaderDelta < 0.5, `header shifted ${settingsTransition.maxHeaderDelta}px`);
    assert(Math.abs(await page.locator('.globaltop').evaluate(element => element.getBoundingClientRect().left) - headerLeftBeforeSettings) < 0.5);
    assert.equal(await page.locator('.page.active').getAttribute('data-page'), 'settings');
    assert.equal(await page.locator('.page.active .pageTitle').textContent(), '功能');
    assert.equal(await page.locator('.listrow[data-panel="panelR79"]').count(), 0);
    assert.equal(await page.locator('.page.active .listrow[data-panel="panelApRightScroll"]').count(), 0);
    assert.equal(await page.locator('#driverMonitoringToggle').count(), 1);
    assert.equal(await page.locator('#isaSuppressionToggle').count(), 1);
    assert.equal(await page.locator('.page.active .listrow[data-panel="panelVisionControl"]').count(), 1);
    await page.locator('#driverMonitoringRow label.toggle').click();
    await page.waitForFunction(() => document.querySelector('#driverMonitoringToggle')?.checked === true);
    assert(requests.some(request => request === 'POST /api/driver-monitoring/config?enabled=1'));
    await page.locator('#isaSuppressionRow label.toggle').click();
    await page.waitForFunction(() => document.querySelector('#isaSuppressionToggle')?.checked === true);
    assert(requests.some(request => request === 'POST /api/isa-suppression/config?enabled=1'));

    await page.locator('#bottomNav [data-page="system"]').click();
    await page.waitForFunction(() => document.querySelector('.page.active')?.dataset.page === 'system');
    await page.locator('.page.active .listrow[data-panel="panelDiag"]').click();
    await page.waitForFunction(() => document.querySelector('#panelDiag')?.classList.contains('show'));
    const systemStatsButton = page.locator('#diagSystemStatsJson');
    assert.equal(await systemStatsButton.isVisible(), true);
    assert.equal(await systemStatsButton.evaluate(button =>
      button.closest('#diagCanBCard .diagButtons') !== null), true);
    const systemStatsLayout = await systemStatsButton.evaluate(button => {
      const buttonBox = button.getBoundingClientRect();
      const gridBox = button.parentElement.getBoundingClientRect();
      return { buttonWidth: buttonBox.width, gridWidth: gridBox.width };
    });
    assert(systemStatsLayout.buttonWidth >= systemStatsLayout.gridWidth * 0.9,
      'System Stats JSON should span the Diagnostics action grid');
    if (process.env.DASHBOARD_SCREENSHOT_DIR) {
      await systemStatsButton.scrollIntoViewIfNeeded();
      await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'diagnostics.png') });
    }
    const [systemStatsDownload] = await Promise.all([
      page.waitForEvent('download'),
      systemStatsButton.click(),
    ]);
    assert.equal(systemStatsDownload.suggestedFilename(), 'T2CAN_SYSTEM_STATS.json');
    await page.waitForFunction(() => !window.downloadInProgress);
    assert(requests.some(request => request === 'GET /api/system/stats'));
    await page.locator('#panelDiag .backbtn').click();
    await page.waitForFunction(() => !document.querySelector('#panelDiag')?.classList.contains('show'));
    await page.locator('#bottomNav [data-page="settings"]').click();
    await page.waitForFunction(() => document.querySelector('.page.active')?.dataset.page === 'settings');

    await page.locator('.page.active .listrow[data-panel="panelNag"]').click();
    await page.waitForFunction(() => document.querySelector('#panelNag')?.classList.contains('show'));
    assert.equal(await page.locator('#panelNag .listrow[data-panel="panelApRightScroll"]').count(), 0);
    assert.equal(await page.locator('#nagDmsToggle').count(), 0);
    for (const removed of ['#nagMethod', '#tsl9InputModeWrap', '#torqueRightScrollWrap', '#tsl9RightPeriodicWrap',
      '#tsl9SequenceWrap', '#tsl9WindowWrap', '#tsl9LegacyRouteWrap', '#nagDiagTsl9']) {
      assert.equal(await page.locator(removed).count(), 0, `removed TSL9 control ${removed}`);
    }
    assert.equal(await page.locator('#modeH').evaluate(button => button.classList.contains('primary')), true, 'Mode H is the default');
    assert.equal(await page.locator('#nagToggle2').isDisabled(), false);
    assert.equal(await page.locator('#nagModeHWarn').isVisible(), false);
    assert.equal(await page.locator('#nagIgnoreApStateWrap').evaluate(row =>
      row.previousElementSibling?.classList.contains('settingToggleRow')), true);
    const advancedCopyLayout = await page.locator('#nagAdvancedOpen').evaluate(button => {
      const title = button.querySelector('.listkey').getBoundingClientRect();
      const description = button.querySelector('.listdesc').getBoundingClientRect();
      return { titleBottom: title.bottom, descriptionTop: description.top,
        titleLeft: title.left, descriptionLeft: description.left };
    });
    assert(advancedCopyLayout.descriptionTop >= advancedCopyLayout.titleBottom - 0.5);
    assert(Math.abs(advancedCopyLayout.descriptionLeft - advancedCopyLayout.titleLeft) < 0.5);

    // Touch select sheet behaviour runs on the Mode H tuning select (TSL9 selects were removed).
    await page.locator('#nagModeHSettingsRow').click();
    await page.waitForFunction(() => document.querySelector('#panelNagModeH')?.classList.contains('show'));
    const selectUnderTest = '#humanV4HoPolicy';
    const openSelectSheet = async () => {
      const result = await page.locator(selectUnderTest).evaluate(select => {
        const pointer = new PointerEvent('pointerdown', {
          bubbles: true,
          cancelable: true,
          isPrimary: true,
          pointerType: 'touch',
        });
        const click = new MouseEvent('click', { bubbles: true, cancelable: true });
        select.dispatchEvent(pointer);
        select.dispatchEvent(click);
        return {
          pointerPrevented: pointer.defaultPrevented,
          clickPrevented: click.defaultPrevented,
        };
      });
      assert.deepEqual(result, { pointerPrevented: true, clickPrevented: true });
      await page.waitForFunction(() => document.querySelector('#selectSheet')?.classList.contains('show'));
    };

    await openSelectSheet();
    await page.locator('#selectSheetCancel').click();
    await page.waitForFunction(() => !document.querySelector('#selectSheet')?.classList.contains('show'));
    assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0);
    assert.equal(await page.evaluate(() => document.activeElement === document.body), true);

    await openSelectSheet();
    await page.locator('#selectSheet .selectChoice').filter({ hasText: 'ALWAYS HO=1' }).click();
    await page.waitForFunction(() => !document.querySelector('#selectSheet')?.classList.contains('show'));
    assert.equal(await page.locator(selectUnderTest).inputValue(), '0');
    assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0);
    await verifyTouchSelect(page, selectUnderTest);
    await openSelectSheet();
    await page.locator('#selectSheetBack').click({ position: { x: 5, y: 5 } });
    await page.waitForFunction(() => !document.querySelector('#selectSheet')?.classList.contains('show'));
    assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0);

    for (const width of [320, 430]) {
      await page.setViewportSize({ width, height: 844 });
      await openSelectSheet();
      await page.waitForTimeout(300);
      const sheetBounds = await page.locator('#selectSheet').evaluate(element => {
        const rect = element.getBoundingClientRect();
        return { left: rect.left, right: rect.right, bottom: rect.bottom, viewportWidth: innerWidth, viewportHeight: innerHeight };
      });
      assert(sheetBounds.left >= 0, `select sheet begins outside ${width}px viewport`);
      assert(sheetBounds.right <= sheetBounds.viewportWidth, `select sheet exceeds ${width}px viewport`);
      assert(sheetBounds.bottom <= sheetBounds.viewportHeight + 1,
        `select sheet exceeds viewport height at ${width}px: ${JSON.stringify(sheetBounds)}`);
      await page.locator('#selectSheetCancel').click();
      assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0);
    }
    await page.setViewportSize({ width: 390, height: 844 });

    await page.locator('#panelNagModeH .backbtn').click();
    await page.waitForFunction(() => !document.querySelector('#panelNagModeH')?.classList.contains('show'));
    if (await page.locator('#panelNag').evaluate(panel => panel.classList.contains('show')))
      await page.locator('#panelNag .backbtn').click();

    if (process.env.DASHBOARD_SCREENSHOT_DIR) await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'settings.png'), fullPage: true });

    await page.getByRole('button', { name: 'LAB' }).click();
    assert.equal(await page.locator('.page.active').getAttribute('data-page'), 'lab');
    await page.locator('.page.active .listrow[data-panel="panelSummon"]').click();
    await page.waitForFunction(() => document.querySelector('#panelSummon')?.classList.contains('show'));
    assert.equal(await page.locator('#panelSummon #r79Mode').count(), 0);
    assert.equal(await page.locator('#panelSummon #sumSession').count(), 1);
    await page.locator('#panelSummon .backbtn').click();
    for (const id of ['panelLabCanARx','panelLabLaneGraph','panelLabParkedInjection','panelLabUlcMonitor']) {
      assert.equal(await page.locator('#'+id).count(), 0, `removed LAB panel ${id}`);
      assert.equal(await page.locator(`[data-panel="${id}"]`).count(), 0, `removed LAB menu ${id}`);
    }
    assert.equal(await page.locator('#labUlcBlind').count(), 0, 'ULC blind spot injection removed');
    assert.equal(await page.locator('#panelLabVisionControl').count(), 0, 'Visual Speed Control no longer belongs to LAB');
    assert.equal(await page.locator('#panelVisionControl').count(), 1, 'Visual Speed Control production panel remains available');
    if (process.env.DASHBOARD_SCREENSHOT_DIR) await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'lab.png'), fullPage: true });

    // Body + Chassis wiring: Mode H stays visible and enabled, with a mismatch banner.
    Object.assign(profile, {
      profile: 3,
      topology: 2,
      topologyName: 'Body + Chassis',
      canA: 'BODY',
      canB: 'CHASSIS',
      canADetectedRole: 2,
      canADetectedRoleName: 'BODY',
      modeHBusReady: false,
      modeHBusMismatchReason: 'CAN_A_BODY',
      nagTorqueSupported: false,
      bodyControlsSupported: true,
    });
    Object.assign(homeSnapshot.fast.ap, { noaActive: false, dasState: 255, dasStateValid: false, displayStateValid: false });
    await page.reload({ waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() => document.querySelector('#apMode')?.textContent === 'AP Unknown');
    assert.equal(await page.locator('#apMode').textContent(), 'AP Unknown');
    assert.equal(await page.locator('#homeNagSignalLabel').textContent(), 'Stock torque Nm');
    assert.equal(await page.locator('#torque').textContent(), '+0.03');
    const canABodyText = '当前 CAN A 识别为 Body CAN，Mode H 需要接入 Party CAN（无 0x370 扭矩报文）';
    await page.waitForFunction(() => !document.querySelector('#homeModeHWarn')?.classList.contains('tuUiHidden'));
    assert.equal(await page.locator('#homeModeHWarn').textContent(), canABodyText);
    assert.equal(await page.locator('#homeModeHWarn').isVisible(), true);
    assert.equal(await page.locator('#nagQuickTile').isVisible(), true, 'Nag tile never hidden by bus detection');
    assert.equal(await page.locator('#homeQuickStrip').isVisible(), true);
    assert.equal(await page.locator('#nagToggle').isDisabled(), false, 'Nag toggle never disabled by bus detection');
    if (process.env.DASHBOARD_SCREENSHOT_DIR) await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'ap-unknown.png') });

    await page.locator('#bottomNav [data-page="settings"]').click();
    assert.equal(await page.locator('#canDetectA').textContent(), 'CAN A: Body CAN');
    assert.equal(await page.locator('#canDetectB').textContent(), 'CAN B: Chassis CAN');
    assert.equal(await page.locator('#canDetectWarn').textContent(), canABodyText);
    assert.equal(await page.locator('#nagSettingsRow').isVisible(), true);
    await page.locator('#nagSettingsRow').click();
    await page.waitForFunction(() => document.querySelector('#panelNag')?.classList.contains('show'));
    assert.equal(await page.locator('#nagModeHWarn').isVisible(), true);
    assert.equal(await page.locator('#nagModeHWarn').textContent(), canABodyText);
    for (const id of ['#nagToggle2', '#modeA', '#modeB', '#modeC', '#modeH', '#nagPauseZeroToggle'])
      assert.equal(await page.locator(id).isDisabled(), false, `${id} must stay enabled`);
    assert.equal(await page.locator('#nagTorqueModeControls').isVisible(), true);
    assert.equal(await page.locator('#nagTorqueLinks').isVisible(), true);
    const mismatchTexts = await page.evaluate(() => {
      const base = { modeHBusReady: false, canADetectedRoleName: 'CHASSIS', canBDetectedRoleName: 'PARTY' };
      const out = {};
      for (const reason of ['WIRING_SWAPPED', 'CAN_A_DETECTING', 'CAN_B_DETECTING']) {
        renderBusStatus({ ...base, modeHBusMismatchReason: reason });
        out[reason] = document.querySelector('#nagModeHWarn').textContent;
      }
      renderBusStatus({ modeHBusReady: false, modeHBusMismatchReason: 'CAN_A_DETECTING', canADetectedRole: 0, canBDetectedRole: 0 });
      out.unknownA = document.querySelector('#canDetectA').textContent;
      return out;
    });
    assert.equal(mismatchTexts.WIRING_SWAPPED, '检测到 CAN 接线可能接反（CAN A: Chassis CAN / CAN B: Party CAN），请检查 CAN A=Party、CAN B=Chassis');
    assert.equal(mismatchTexts.CAN_A_DETECTING, '正在自动识别 CAN A（未收到 Party CAN 0x370 报文，Mode H 待命）');
    assert.equal(mismatchTexts.CAN_B_DETECTING, '正在自动识别 CAN B（未收到 Chassis CAN 报文，Mode H 待命）');
    assert.equal(mismatchTexts.unknownA, 'CAN A: 识别中…');
    // Detection locking later must clear the banner through periodic /api/profile/status polling.
    Object.assign(profile, { canADetectedRole: 1, canADetectedRoleName: 'PARTY', modeHBusReady: true, modeHBusMismatchReason: 'NONE' });
    await page.waitForFunction(() => document.querySelector('#nagModeHWarn')?.classList.contains('tuUiHidden')
      && document.querySelector('#canDetectA')?.textContent === 'CAN A: Party CAN', null, { timeout: 6000 });
    assert.equal(await page.locator('#homeModeHWarn').evaluate(e => e.classList.contains('tuUiHidden')), true);
    if (process.env.DASHBOARD_SCREENSHOT_DIR) {
      await page.keyboard.press('Escape');
      await page.waitForTimeout(700);
      await page.screenshot({ path: path.join(process.env.DASHBOARD_SCREENSHOT_DIR, 'body-chassis-mode-h.png') });
    }
    assert.deepEqual(pageErrors, []);

    await page.addInitScript(() => {
      Object.defineProperty(window, 'PointerEvent', { configurable: true, value: undefined });
      const nativeSelectFocus = HTMLSelectElement.prototype.focus;
      window.__nativeSelectFocusCalls = 0;
      HTMLSelectElement.prototype.focus = function (...args) {
        window.__nativeSelectFocusCalls += 1;
        return nativeSelectFocus.apply(this, args);
      };
    });
    const fallbackErrorStart = pageErrors.length;
    await page.goto(`${testOrigin}/`, { waitUntil: 'domcontentloaded' });
    await page.waitForFunction(() => document.querySelector('#apMode')?.textContent === 'AP Unknown');
    await page.locator('#bottomNav [data-page="settings"]').click();
    await page.locator('#nagSettingsRow').click();
    await page.waitForFunction(() => document.querySelector('#panelNag')?.classList.contains('show'));
    await page.locator('#nagModeHSettingsRow').click();
    await page.waitForFunction(() => document.querySelector('#panelNagModeH')?.classList.contains('show'));
    await verifyTouchSelect(page, '#humanV4HoPolicy', true);
    assert.equal(await page.evaluate(() => window.__nativeSelectFocusCalls), 0);
    assert.deepEqual(pageErrors.slice(fallbackErrorStart), []);
    await page.close();
  } finally {
    await browser.close();
  }
}

main().then(
  () => process.stdout.write('dashboard 2027 browser behavior: PASS\n'),
  error => {
    process.stderr.write(`${error.stack || error}\n`);
    process.exitCode = 1;
  },
);
