const test = require("node:test");
const assert = require("node:assert/strict");
const fs = require("node:fs");
const path = require("node:path");
const vm = require("node:vm");

const read = file => fs.readFileSync(path.join(__dirname, "..", file), "utf8");
const window = {dispatchEvent() {}};
for (const file of ["review-data.js", "plate-previews.js"]) {
  vm.runInNewContext(read(file), {window, Event}, {filename:file});
}
const {plates, tables, papers, training} = window.REVIEW_DATA;
const html = read("index.html");

test("Only manuscript figures appear in the viewer, highlights and previews", () => {
  const figures = Array.from(plates, item => item.id);
  assert.deepEqual(figures, Array.from({length:21}, (_, i) => "figure-" + (i + 1)));
  assert.deepEqual(Object.keys(window.PLATE_PREVIEWS), figures);
  const gallery = html.split('id="figures"')[1].split("</section>")[0];
  assert.doesNotMatch(gallery, /table/i);
  for (const [, id] of gallery.matchAll(/href="#(figure-\d+)"/g)) assert.ok(figures.includes(id));
  for (const {id, path:asset} of plates) {
    assert.equal(asset, "assets/plates/" + id + ".webp");
    assert.ok(fs.existsSync(path.join(__dirname, "..", asset)));
  }
});

test("Each paper table has one home after the viewer, including both parts of Table XII", () => {
  const chapters = html.split('id="theory"')[1];
  const anchors = Array.from(chapters.matchAll(/data-tables="([\d ]+)"/g))
    .flatMap(m => m[1].split(" ").map(n => "table-" + n));
  for (const [, id] of chapters.matchAll(/id="(table-\d+)"/g)) anchors.push(id);
  assert.deepEqual(anchors.sort(), Object.keys(tables).sort());
  assert.equal(anchors.length, 14);
  assert.equal(tables["table-12"].parts.length, 2);
  assert.equal(tables["table-12"].parts[0].rows.length, papers.filter(p => p.setting).length);
  assert.equal(tables["table-14"].parts.length, 0);
  assert.ok(training.every(s => s.data_url && papers.some(p => p.id === s.id)));
});

test("Table data uses the compiled paper's reference numbers and consistent columns", () => {
  const numbers = new Set(papers.map(p => p.number));
  for (const [id, {page, parts}] of Object.entries(tables)) {
    assert.ok(page > 0, id);
    if (id !== "table-14") assert.ok(parts.length, id);
    for (const {columns, rows} of parts) {
      assert.ok(rows.length, id);
      for (const row of rows) assert.equal(row.length, columns.length, id);
      for (const cell of [columns, ...rows].flat()) {
        assert.doesNotMatch(cell, /\\|\$/, id);
        for (const [, n] of cell.matchAll(/href="#paper-(\d+)"/g)) assert.ok(numbers.has(+n), id);
      }
    }
  }
});

test("Task condition cards and Table VI give the same assumptions and citations", () => {
  const {conditions} = window.REVIEW_DATA;
  const rows = tables["table-6"].parts[0].rows;
  const numbers = new Map(papers.map(p => [p.id, p.number]));
  assert.equal(rows.length, conditions.length);
  for (const [i, item] of conditions.entries()) {
    assert.equal(rows[i][0], item.condition);
    for (const [j, role] of ["servo", "model", "policy"].entries()) {
      const {text, refs} = item[role];
      const cell = rows[i][j + 1];
      const citations = Array.from(cell.matchAll(/href="#paper-(\d+)"/g), m => +m[1]);
      assert.equal(cell.replace(/<a [^>]+>\[\d+\]<\/a>/g, "").trim(), text);
      assert.deepEqual(citations, Array.from(refs, id => numbers.get(id)));
    }
  }
});
