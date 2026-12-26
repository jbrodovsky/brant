// Asks for the diagrams a few times a second, and draws what has changed.
"use strict";

const PAUSE_MS = 300;
const at = (id) => document.getElementById(id);
const dark = matchMedia("(prefers-color-scheme: dark)");

/// What the program said last, as text and as an object.
let answer = "";
let state = null;
/// The key of the diagram that is shown.
let chosen = null;
/// The last picture of each diagram, for while it can't be drawn.
const pictures = new Map();
/// Counts what was shown, so that a drawing that took longer than a newer one is thrown away.
let turn = 0;

function useTheme() {
  mermaid.initialize({
    startOnLoad: false,
    securityLevel: "strict",
    theme: dark.matches ? "dark" : "default",
    // Wider than usual, so that the names of the ports have room on the wires.
    flowchart: { nodeSpacing: 70, rankSpacing: 90 },
  });
}

function element(name, text, className) {
  const made = document.createElement(name);
  made.textContent = text;
  if (className) made.className = className;
  return made;
}

/// Puts what stands between backticks into `code`.
function withCode(text) {
  const parts = text.split("`").map((part, index) => (index % 2 ? element("code", part) : part));
  const made = document.createElement("div");
  made.append(...parts);
  return made;
}

/// Gives each diagram a key: its name, which stays the same while others are written above it, and a number, because two
/// can have the same name or none yet.
function withKeys(diagrams) {
  const seen = new Map();
  return diagrams.map((diagram) => {
    const number = seen.get(diagram.name) ?? 0;
    seen.set(diagram.name, number + 1);
    return { ...diagram, key: `${number} ${diagram.name}` };
  });
}

const countOf = (problems, severity) => problems.filter((problem) => problem.severity === severity).length;
const words = (number, word) => (number ? [`${number} ${word}${number === 1 ? "" : "s"}`] : []);

function showTabs(diagrams) {
  const tabs = diagrams.map((diagram) => {
    const tab = element("button", diagram.name || "(no name)");
    tab.type = "button";
    tab.setAttribute("aria-pressed", String(diagram.key === chosen));
    if (diagram.problems.length) {
      const severity = countOf(diagram.problems, "mistake") ? "mistake" : "question";
      tab.append(element("b", String(diagram.problems.length), severity));
    }
    tab.addEventListener("click", () => {
      chosen = diagram.key;
      show();
    });
    return tab;
  });
  at("tabs").replaceChildren(...tabs);
}

function showProblems(problems) {
  const items = problems.map((problem) => {
    const item = element("li", "", problem.severity);
    const word = problem.severity === "mistake" ? "Mistake" : "Question";
    item.append(element("span", `${word}, line ${problem.line}`), withCode(problem.message));
    return item;
  });
  at("problems").replaceChildren(...items);
  const parts = [
    ...words(countOf(problems, "mistake"), "mistake"),
    ...words(countOf(problems, "question"), "question"),
  ];
  at("summary").textContent = parts.join(", ") || "No mistakes in the wires";
}

function notice(text) {
  at("notice").textContent = text;
  at("notice").hidden = !text;
}

/// Draws `diagram`, or leaves its last picture there, pale.
async function draw(diagram) {
  const drawing = at("drawing");
  const mine = turn;
  let isOld = !diagram.mermaid;
  if (diagram.mermaid) {
    const id = `picture${mine}`;
    try {
      const { svg } = await mermaid.render(id, diagram.mermaid);
      if (mine !== turn) return;
      pictures.set(diagram.key, svg);
    } catch (error) {
      // Mermaid leaves its own picture of an error behind.
      document.getElementById(`d${id}`)?.remove();
      console.error(error);
      isOld = true;
    }
  }
  if (mine !== turn) return;
  drawing.innerHTML = pictures.get(diagram.key) ?? "";
  drawing.classList.toggle("old", isOld);
  if (isOld) notice(drawing.innerHTML ? "It can't be drawn as it is now. This is how it was before." : "It can't be drawn yet.");
}

async function show() {
  turn += 1;
  const { file, sheet } = state;
  document.title = `${file}: brant diagram`;
  at("file").textContent = file;
  notice("");
  if (sheet.problem) {
    // The diagrams are still those from before.
    const before = at("drawing").innerHTML ? " This is how it was before." : "";
    notice(`The file can't be read as it is now.${before}`);
    at("drawing").classList.add("old");
    showProblems([sheet.problem]);
    return;
  }
  const diagrams = withKeys(sheet.diagrams);
  const diagram = diagrams.find((one) => one.key === chosen) ?? diagrams[0];
  chosen = diagram?.key ?? null;
  showTabs(diagrams);
  at("documentation").textContent = diagram?.documentation ?? "";
  if (!diagram) {
    notice("There is no diagram! in this file yet.");
    at("drawing").replaceChildren();
    at("problems").replaceChildren();
    at("summary").textContent = "";
    return;
  }
  showProblems(diagram.problems);
  await draw(diagram);
}

async function ask() {
  try {
    const response = await fetch("diagrams.json");
    const text = await response.text();
    if (text !== answer) {
      answer = text;
      state = JSON.parse(text);
      await show();
    }
  } catch {
    // The program has ended. It may start again.
    answer = "";
    notice("brant diagram doesn't run any more. Start it again to go on.");
    at("drawing").classList.add("old");
  }
  setTimeout(ask, PAUSE_MS);
}

at("size").addEventListener("click", () => {
  const isFull = at("drawing").classList.toggle("full");
  at("size").setAttribute("aria-pressed", String(isFull));
});
dark.addEventListener("change", () => {
  useTheme();
  if (state) show();
});
useTheme();
ask();
