// Check the local menu without ROS. Add --browser to check the real HTML controls.
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const os = require('node:os');
const vm = require('node:vm');
const { execFileSync } = require('node:child_process');
const { pathToFileURL } = require('node:url');
const packageRoot = path.resolve(__dirname, '..');
const html = fs.readFileSync(path.join(packageRoot, 'sh', 'manager_command_builder.html'), 'utf8');
const script = html.match(/<script id="builder-script">([\s\S]*?)<\/script>/)[1];
const context = {};
vm.runInNewContext(script, context);
const model = context.ManagerCommandBuilder;
const plain = value => JSON.parse(JSON.stringify(value));
const flags = command => Object.fromEntries(command.split(' ').slice(3).map(item => item.split(':=')));
const shell = fs.readFileSync(path.join(packageRoot, 'sh', 'choose_manager_mode.sh'), 'utf8');
const terminalKeys = shell.match(/readonly -a SWITCHES=\(([\s\S]*?)\)/)[1].trim().split(/\s+/);
assert.deepEqual(plain(model.switches.map(item => item[0])), terminalKeys);
assert.equal(model.switches.length, 17);
assert.equal(new Set(model.switches.map(item => item[0])).size, 17);
for (const mode of ['base', 'defaults', 'all']) {
  const state = model.preset(mode);
  const actual = flags(model.command(state));
  assert.equal(Object.keys(actual).length, 18);
  for (const key of terminalKeys) {
    let expected = false;
    if (['enable_physical_fault_timeout', 'enable_vehicle_recovery_monitor'].includes(key)) expected = true;
    if (mode !== 'base' && ['enable_steering_proxy', 'enable_acceleration_proxy', 'enable_steering_faults',
      'enable_acceleration_faults', 'enable_lidar_path', 'enable_gnss_path', 'enable_trajectory_proxy'].includes(key)) expected = true;
    if (mode === 'all' && ['enable_cyclist_preview', 'enable_cyclist_control', 'enable_goal_stop_monitor',
      'enable_goal_stop', 'enable_manual_recovery'].includes(key)) expected = true;
    assert.equal(actual[key], String(expected), mode + ': ' + key);
  }
  assert.equal(actual.record_manager_console, 'true');
}
// Every combination of faults/replay/stopping retains required proxies and monitoring.
const dependencyKeys = ['enable_steering_proxy', 'enable_acceleration_proxy', 'enable_steering_faults',
  'enable_acceleration_faults', 'use_recorded_steering', 'use_recorded_acceleration',
  'enable_goal_stop', 'enable_goal_stop_monitor', 'random_progress'];
for (let bits = 0; bits < (1 << dependencyKeys.length); bits++) {
  const state = model.preset('base');
  dependencyKeys.forEach((key, index) => { state[key] = !!(bits & (1 << index)); });
  model.dependencies(state);
  for (const axis of ['steering', 'acceleration']) {
    if (state['enable_' + axis + '_faults'] || state['use_recorded_' + axis]) assert.ok(state['enable_' + axis + '_proxy']);
  }
  if (state.enable_goal_stop || state.random_progress) assert.ok(state.enable_goal_stop_monitor);
  assert.deepEqual(plain(model.dependencies(state)), []);
}
for (const panel of model.panels) {
  const state = model.preset('base');
  model.setPanel(state, panel, true);
  assert.ok(model.panelEnabled(state, panel), panel[0]);
  model.setPanel(state, panel, false);
  assert.equal(model.panelEnabled(state, panel), false, panel[0]);
}
let state = model.preset('defaults');
state.record_manager_console = false;
state.manager_console_log_directory = "/media/adeye/Ubuntu/Olha's logs/$HOME; echo test";
const quoted = model.command(state);
assert.ok(quoted.includes('record_manager_console:=false'));
assert.ok(quoted.endsWith("'manager_console_log_directory:=/media/adeye/Ubuntu/Olha'\"'\"'s logs/$HOME; echo test'"));
for (const bad of ['one\ntwo', 'one\rtwo', 'one\x00two']) {
  state.manager_console_log_directory = bad;
  assert.throws(() => model.command(state), /one line/);
}
state = model.preset('base');
model.setPanel(state, model.panels.find(panel => panel[0] === 'progress'), true);
assert.ok(state.enable_goal_stop_monitor);
assert.equal(state.enable_goal_stop, false);
assert.equal(state.enable_steering_faults, false);
assert.equal(model.preset('defaults').manager_console_log_directory, '');
assert.ok(!html.includes('<script src='));
assert.ok(!html.includes('localStorage'));
assert.ok(!/\b(fetch|XMLHttpRequest|WebSocket)\b/.test(script));
// Parse the production script as ES5 when the existing GUI toolchain is available.
const acornPath = path.resolve(packageRoot, '../../../../../AD-EYE-GUI/node_modules/acorn');
if (fs.existsSync(acornPath)) require(acornPath).parse(script, { ecmaVersion: 5 });
console.log('PASS: 17 switches, presets, 512 dependency combinations, panel shortcuts, quoting and offline-only behavior');
if (!process.argv.includes('--browser')) process.exit(0);

function browserChecks() {
  var failures = [], checks = 0;
  function check(condition, name) { checks++; if (!condition) failures.push(name); }
  function get(id) { return document.getElementById(id); }
  function set(id, checked) {
    var input = get(id);
    input.checked = checked;
    input.dispatchEvent(new Event('change', { bubbles: true }));
  }
  function hasFlag(key, value) { return get('command').value.indexOf(key + ':=' + value) >= 0; }
  check(document.querySelectorAll('#detailed-view input[type=checkbox]').length === 18, 'all boolean controls shown');
  check(get('switch-enable_steering_faults').checked, 'defaults visible');
  check(!get('switch-enable_goal_stop').checked, 'goal stopping initially off');
  check(get('command').value.indexOf('\n') < 0, 'command has one line');
  set('switch-enable_steering_proxy', false);
  check(get('switch-enable_steering_proxy').checked, 'required proxy restored visibly');
  check(get('notice').textContent.indexOf('enable_steering_proxy') >= 0, 'dependency explained');
  get('preset-base').click();
  check(!get('switch-enable_steering_proxy').checked, 'base preset');
  set('switch-use_recorded_acceleration', true);
  check(get('switch-enable_acceleration_proxy').checked, 'replay adds proxy');
  check(!get('replay-summary').hidden, 'bag instructions visible');
  check(get('replay-remaps').textContent.indexOf('/replay/acceleration_requested_phy') >= 0, 'correct replay remap');
  get('tab-panels').click();
  check(get('detailed-view').hidden && !get('panels-view').hidden, 'panel tab');
  set('panel-goal-stop', true);
  check(hasFlag('enable_goal_stop_monitor', true), 'goal-stop adds monitor');
  set('panel-steering', true);
  set('panel-acceleration', true);
  check(hasFlag('enable_steering_faults', true) && hasFlag('enable_acceleration_faults', true), 'multiple panels');
  set('panel-delay', true);
  check(!get('random-summary').hidden, 'random panel instructions');
  set('panel-progress', true);
  check(hasFlag('enable_goal_stop_monitor', true), 'random progress adds monitor');
  check(get('command').value.indexOf('random_delay:=') < 0, 'no invented random launch flag');
  get('preset-all').click();
  check(hasFlag('enable_cyclist_control', true), 'everything includes road-user controls');
  check(hasFlag('record_physical_commands', false), 'everything leaves recording off');
  check(hasFlag('use_recorded_acceleration', false), 'everything keeps live inputs');
  get('tab-detailed').click();
  set('switch-record_manager_console', false);
  check(hasFlag('record_manager_console', false), 'console switch');
  var folder = get('log-directory');
  folder.value = "/media/adeye/test logs/Olha's logs";
  folder.dispatchEvent(new Event('input', { bubbles: true }));
  check(get('command').value.indexOf("Olha'\"'\"'s logs'") >= 0, 'folder quoting');
  check(!get('copy-command').disabled, 'valid command copy enabled');
  var expected = get('command').value;
  var originalCopy = document.execCommand;
  document.execCommand = function (command) { check(command === 'copy', 'copy called'); return true; };
  get('copy-command').click();
  check(get('command').value.substring(get('command').selectionStart, get('command').selectionEnd) === expected, 'whole command selected');
  check(get('notice').textContent.indexOf('copied') >= 0, 'copy confirmation');
  document.execCommand = function () { return false; };
  get('copy-command').click();
  check(get('notice').textContent.indexOf('Ctrl+C') >= 0, 'manual copy fallback');
  document.execCommand = originalCopy;
  get('command').value = 'roslaunch edited-by-user';
  check(get('command').value === 'roslaunch edited-by-user', 'preview editable');
  set('switch-enable_gnss_path', false);
  check(get('command').value !== 'roslaunch edited-by-user', 'settings rebuild preview');
  get('preset-defaults').click();
  check(get('log-directory').value === '', 'reset clears folder override');
  check(!get('switch-enable_goal_stop').checked, 'reset restores defaults');
  check(get('switch-enable_physical_fault_timeout').checked, 'expiry default restored');
  check(document.querySelectorAll('.badge').length === 2, 'GPS labels in both views');
  check(document.documentElement.scrollWidth <= window.innerWidth, 'no page horizontal overflow');
  var ids = {};
  Array.prototype.forEach.call(document.querySelectorAll('[id]'), function (node) {
    check(!ids[node.id], 'unique element ID: ' + node.id); ids[node.id] = true;
  });
  ['tab-detailed', 'tab-panels'].forEach(function (tab) {
    get(tab).click();
    Array.prototype.forEach.call(document.querySelectorAll('.setting, .card, textarea'), function (node) {
      if (!node.offsetWidth) return;
      var bounds = node.getBoundingClientRect();
      check(bounds.left >= -1 && bounds.right <= window.innerWidth + 1, 'content stays in viewport: ' + node.className);
      check(node.scrollWidth <= node.clientWidth + 1, 'no horizontal scrolling: ' + node.className);
    });
  });
  var report = document.createElement('pre');
  report.id = 'browser-report';
  report.textContent = JSON.stringify({ width: window.innerWidth, checks: checks, failures: failures });
  document.body.appendChild(report);
}

const browser = process.env.MENU_BROWSER || [
  'C:/Program Files/Google/Chrome/Application/chrome.exe',
  'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',
  '/usr/bin/chromium', '/usr/bin/google-chrome'
].find(file => fs.existsSync(file));
assert.ok(browser, 'Set MENU_BROWSER to a Chromium browser executable');
const temporary = fs.mkdtempSync(path.join(os.tmpdir(), 'adeye-menu-'));
const fixture = path.join(temporary, 'menu-test.html');
fs.writeFileSync(fixture, html.replace('</body>', '<script>(' + browserChecks.toString() + ')();</script></body>'));
// Chrome on Windows clamps very small desktop windows, so use distinct real sizes.
for (const width of [1440, 1366, 1024, 768, 540]) {
  const output = execFileSync(browser, ['--headless', '--disable-gpu', '--no-first-run',
    '--no-default-browser-check', '--disable-background-networking', '--disable-extensions',
    '--user-data-dir=' + path.join(temporary, 'profile-' + width), '--window-size=' + width + ',1000',
    '--dump-dom', '--virtual-time-budget=1500', pathToFileURL(fixture).href],
  { timeout: 30000, maxBuffer: 4 * 1024 * 1024, encoding: 'utf8', stdio: ['ignore', 'pipe', 'pipe'] });
  const match = output.match(/<pre id="browser-report">([\s\S]*?)<\/pre>/);
  assert.ok(match, 'Browser test did not finish: ' + output.slice(-1500));
  const result = JSON.parse(match[1].replace(/&quot;/g, '"').replace(/&gt;/g, '>').replace(/&lt;/g, '<').replace(/&amp;/g, '&'));
  console.log(JSON.stringify(result));
  assert.deepEqual(result.failures, []);
}
console.log('Browser fixtures: ' + temporary);
