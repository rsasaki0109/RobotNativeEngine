// Links to a simulator's settings, and its results as a file. The same file is in
// web/vio_sim and web/lidar_sim (a test keeps the copies identical).
//
// A link holds a versioned base64url JSON document in the URL's hash, `#sim=...`:
// { v: 1, sim: "<page>", c: { <control id>: <value> } }. Nothing is uploaded.
// Opening a link checks every value against the page's own controls before it
// changes any of them: a select's value must be one of its options, a slider's
// or number's inside its min and max and on its step, a checkbox's a boolean;
// an unknown control, version or page rejects the whole link. The values are
// applied in order, each with the `input` and `change` events a person's edit
// sends, so a select whose options depend on an earlier one (a scene's paths)
// is checked against the options that earlier value gives. Opening a link does
// not start a run.

export const VERSION = 1;
export const PREFIX = "#sim=";
const MAX_BYTES = 8192;

const fail = (why) => { throw new Error(`This settings link is not valid: ${why}.`); };

/** The current values of the controls `ids` (in that order). */
export function readSettings(doc, ids) {
  const out = {};
  for (const id of ids) {
    const el = doc.getElementById(id);
    if (!el) fail(`no control ${id}`);
    out[id] = el.type === "checkbox" ? el.checked : el.value;
  }
  return out;
}

/** `value` as the control `el` takes it, or an error saying why not. */
export function checkValue(el, value) {
  if (el.type === "checkbox") {
    if (typeof value !== "boolean") fail(`${el.id} must be true or false`);
    return value;
  }
  if (typeof value !== "string" || value.length > 64) fail(`${el.id} must be a short string`);
  if (el.tagName === "SELECT") {
    if (![...el.options].some((o) => o.value === value)) fail(`${el.id} has no option ${JSON.stringify(value)}`);
    return value;
  }
  if (el.type === "range" || el.type === "number") {
    const v = Number(value);
    if (value.trim() === "" || !Number.isFinite(v)) fail(`${el.id} must be a number`);
    const min = el.min === "" ? -Infinity : Number(el.min), max = el.max === "" ? Infinity : Number(el.max);
    if (v < min || v > max) fail(`${el.id} must be within ${el.min} and ${el.max}`);
    const step = el.step === "" ? 1 : el.step === "any" ? NaN : Number(el.step);
    if (Number.isFinite(step) && step > 0) {
      const k = (v - (Number.isFinite(min) ? min : 0)) / step;
      if (Math.abs(k - Math.round(k)) > 1e-6) fail(`${el.id} must be on a step of ${el.step}`);
    }
    return value;
  }
  fail(`${el.id} cannot be shared`);
}

function toBase64Url(bytes) {
  let s = "";
  for (const b of bytes) s += String.fromCharCode(b);
  return btoa(s).replace(/\+/g, "-").replace(/\//g, "_").replace(/=+$/, "");
}
function fromBase64Url(token) {
  const s = atob(token.replace(/-/g, "+").replace(/_/g, "/") + "=".repeat((4 - (token.length % 4)) % 4));
  return Uint8Array.from(s, (c) => c.charCodeAt(0));
}

/** The hash (`#sim=...`) of `settings` for page `sim`. */
export function encode(sim, settings) {
  const bytes = new TextEncoder().encode(JSON.stringify({ v: VERSION, sim, c: settings }));
  if (bytes.length > MAX_BYTES) fail("too long");
  return PREFIX + toBase64Url(bytes);
}

/** The settings in `hash` for page `sim`, as { id: value } in link order; null without a
 * link. Only the document's shape is checked here: `apply` checks each value. */
export function decode(hash, sim) {
  if (!hash || !hash.startsWith(PREFIX)) return null;
  const token = hash.slice(PREFIX.length);
  if (!token || token.length > Math.ceil((MAX_BYTES * 4) / 3) || !/^[A-Za-z0-9_-]+$/.test(token) || token.length % 4 === 1) {
    fail("not base64url");
  }
  let doc;
  try {
    doc = JSON.parse(new TextDecoder("utf-8", { fatal: true }).decode(fromBase64Url(token)));
  } catch {
    fail("not JSON");
  }
  if (!doc || typeof doc !== "object" || Array.isArray(doc)) fail("not an object");
  const keys = Object.keys(doc).sort().join(",");
  if (keys !== "c,sim,v") fail("unexpected fields");
  if (doc.v !== VERSION) fail(`version ${doc.v} is not ${VERSION}`);
  if (doc.sim !== sim) fail(`it is for ${JSON.stringify(doc.sim)}, not ${sim}`);
  if (!doc.c || typeof doc.c !== "object" || Array.isArray(doc.c)) fail("no settings");
  return doc.c;
}

/**
 * Sets the controls to `settings` (from `decode`), which may name only ids in `allowed`.
 * Every value is checked before the next is set, against the control as the earlier values
 * left it; on an error the controls set so far are put back.
 */
export function apply(doc, settings, allowed) {
  const Event = doc.defaultView.Event;
  for (const id of Object.keys(settings)) if (!allowed.includes(id)) fail(`${id} is not a shared setting`);
  const before = readSettings(doc, allowed);
  const set = (el, v) => {
    if (el.type === "checkbox") el.checked = v;
    else el.value = v;
    el.dispatchEvent(new Event("input", { bubbles: true }));
    el.dispatchEvent(new Event("change", { bubbles: true }));
  };
  const done = [];
  try {
    // In the page's order, so a control is set after the ones its options depend on.
    for (const id of allowed) {
      if (!Object.hasOwn(settings, id)) continue;
      const el = doc.getElementById(id);
      set(el, checkValue(el, settings[id]));
      done.push(id);
    }
  } catch (err) {
    for (const id of done) set(doc.getElementById(id), before[id]);
    throw err;
  }
}

/** A link to `base` (a URL, its hash replaced) with the settings of `ids`. */
export function link(base, doc, sim, ids) {
  const url = new URL(base);
  url.hash = encode(sim, readSettings(doc, ids));
  return url.href;
}

/** Saves `object` as a pretty-printed JSON file called `name`. */
export function downloadJson(doc, name, object) {
  const url = URL.createObjectURL(new Blob([JSON.stringify(object, null, 2) + "\n"], { type: "application/json" }));
  const a = doc.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 60000);
}
