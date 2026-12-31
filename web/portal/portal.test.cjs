// Checks of the Pages top page (web/portal): old G1 links forward to g1/, the language
// choice, and every card links to a page the Pages workflow deploys.
// Run: node web/portal/portal.test.cjs
'use strict';
const assert = require('node:assert/strict');
const fs = require('node:fs');
const path = require('node:path');
const { g1Target, language } = require('./portal.js');

const site = 'https://rsasaki0109.github.io/RobotNativeEngine/';
// No hash: the top page itself.
assert.equal(g1Target(site), null);
assert.equal(g1Target(`${site}?lang=ja`), null);
assert.equal(g1Target(`${site}#`), null);
// A hash was a G1 link (a share link or an anchor): g1/ with the query and hash as they were.
assert.equal(g1Target(`${site}?lang=en#rne=eyJ2ZXJzaW9uIjoxfQ`), `${site}g1/?lang=en#rne=eyJ2ZXJzaW9uIjoxfQ`);
assert.equal(g1Target(`${site}#demo-gallery`), `${site}g1/#demo-gallery`);
assert.equal(g1Target(`${site}index.html#rne=x`), `${site}g1/#rne=x`);
assert.equal(g1Target('http://127.0.0.1:8000/#rne=x'), 'http://127.0.0.1:8000/g1/#rne=x');

assert.equal(language(`${site}?lang=ja`, ['en-US']), 'ja');
assert.equal(language(`${site}?lang=en`, ['ja-JP']), 'en');
assert.equal(language(site, ['ja-JP', 'en']), 'ja');
assert.equal(language(site, ['en-GB']), 'en');
assert.equal(language(`${site}?lang=fr`, []), 'en');

// Every link on the page goes to a deployed page or off the site, and every deployed page has
// a card. The workflow puts g1/, vio_sim/, lidar_sim/ and robot_sim/ beside this page.
const html = fs.readFileSync(path.join(__dirname, 'index.html'), 'utf8');
const hrefs = [...html.matchAll(/href="([^"]+)"/g)].map((m) => m[1]);
const local = hrefs.filter((h) => !/^https?:/.test(h));
assert.deepEqual(local.sort(), ['g1/', 'g1_party/', 'legged_sim/', 'lidar_sim/', 'robot_sim/', 'vio_sim/']);
const workflow = fs.readFileSync(path.join(__dirname, '../../.github/workflows/pages.yml'), 'utf8');
for (const dir of local) assert.ok(workflow.includes(`site/${dir}`), `pages.yml deploys site/${dir}`);
// Each block of text has both languages.
assert.equal((html.match(/<span lang="en">/g) || []).length, (html.match(/<span lang="ja">/g) || []).length);
console.log('PASS: G1 link forwarding, language choice, links and both languages');
