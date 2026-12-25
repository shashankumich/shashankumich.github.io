// Checks that what the page says matches the data and files behind it.
// Run: node --test test/*.test.js
"use strict";
const test = require("node:test");
const assert = require("node:assert");
const fs = require("node:fs");
const path = require("node:path");

const read = (f) => fs.readFileSync(path.join(__dirname, "..", f), "utf8");
const page = read("index.html");
const flights = JSON.parse(read("data/flights.json"));
const papers = page.match(/<article class="entry"[\s\S]*?<\/article>/g);

test("the demo's headline claim matches the recorded flights", () => {
  const lower = flights.runs.map((r) => Math.round(100 * (1 - r.rms.invariant / r.rms.standard)));
  assert.strictEqual(flights.standIn, false);
  assert.strictEqual(flights.runs.length, 9);
  assert.strictEqual(page.match(/<span id="claim">(.*?)<\/span>/)[1], `${Math.min(...lower)} to ${Math.max(...lower)}%`);
});

test("the demo starts on a flight that was recorded", () => {
  const start = (list) => read("js/main.js").match(new RegExp(list + '\\.value = "(.*?)"'))[1];
  assert.ok(flights.runs.some((r) => r.flight === start("flightSel") && r.noise === start("levelSel")));
});

test("every paper has a headline, a sketch, a reason it matters and a citation", () => {
  for (const p of papers) {
    const name = p.match(/id="(.*?)"/)[1];
    assert.match(p, /<h3>[^<]{20,}<\/h3>/, name);
    assert.match(p, /<svg class="fig"/, name);
    assert.match(p, /<div class="about">\s*<p>[\s\S]{80,}?<\/p>/, name);
    assert.match(p, /<div class="cite">[\s\S]*<strong>S\. Verma<\/strong>[\s\S]*<i>.*\d{4}/, name);
  }
});

test("papers are listed newest first, and all of them are in the BibTeX file", () => {
  const years = papers.map((p) => Number(p.match(/<i>.*?(\d{4})(?: \(accepted\))?\.<\/i>/)[1]));
  assert.deepStrictEqual(years, [...years].sort((a, b) => b - a));
  const bib = read("papers.bib").replace(/[{}]/g, "").toLowerCase();
  const titles = papers.map((p) => p.match(/<p class="title">([\s\S]*?)<\/p>/)[1].replace(/<[^>]+>/g, "").toLowerCase());
  for (const t of titles) assert.ok(bib.includes(t), t);
  assert.strictEqual((bib.match(/^@/gm) || []).length, papers.length);
});

test("links within the page lead somewhere", () => {
  for (const [, id] of page.matchAll(/href="#([^"]+)"/g)) assert.ok(page.includes(`id="${id}"`), id);
  for (const [, file] of page.matchAll(/(?:href|src|poster)="((?!https?:|#|data:)[^"]+)"/g)) assert.ok(fs.existsSync(path.join(__dirname, "..", file)), file);
});

test("the video is small enough to load on a phone", () => {
  assert.ok(fs.statSync(path.join(__dirname, "../video/research.mp4")).size < 4e6);
});

test("no email address or phone number on the page", () => {
  assert.doesNotMatch(page, /mailto:|tel:|[\w.]+@[\w-]+\.\w+/);
  assert.doesNotMatch(page.replace(/<[^>]+>/g, " "), /\(?\d{3}\)?[ .-]\d{3}[ .-]\d{4}/);
});
