// Asks for the diagrams a few times a second, and draws what has changed.
"use strict";

const PAUSE_MS = 300;
const at = (id) => document.getElementById(id);
const dark = matchMedia("(prefers-color-scheme: dark)");

/// What the program said last, as text and as an object.
let answer = "";
let state = null;
/// The name of the diagram that is shown. A name stays the same while others are written above it.
let chosen = null;
/// The last picture of each diagram, for while it can't be drawn.
const pictures = new Map();
let count = 0;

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

const countOf = (problems, severity) => problems.filter((problem) => problem.severity === severity).length;
const words = (number, word) => (number ? [`${number} ${word}${number === 1 ? "" : "s"}`] : []);

function showTabs(diagrams) {
  const tabs = diagrams.map((diagram) => {
    const tab = element("button", diagram.name || "(no name)");
    tab.type = "button";
    tab.setAttribute("aria-pressed", String(diagram.name === chosen));
    if (diagram.problems.length) {
      const severity = countOf(diagram.problems, "mistake") ? "mistake" : "question";
      tab.append(element("b", String(diagram.problems.length), severity));
    }
    tab.addEventListener("click", () => {
      chosen = diagram.name;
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
  let isOld = !diagram.mermaid;
  if (diagram.mermaid) {
    count += 1;
    const id = `picture${count}`;
    try {
      const { svg } = await mermaid.render(id, diagram.mermaid);
      pictures.set(diagram.name, svg);
    } catch (error) {
      // Mermaid leaves its own picture of an error behind.
      document.getElementById(`d${id}`)?.remove();
      console.error(error);
      isOld = true;
    }
  }
  if (diagram.name !== chosen) return;
  drawing.innerHTML = pictures.get(diagram.name) ?? "";
  drawing.classList.toggle("old", isOld);
  if (isOld) notice(drawing.innerHTML ? "It can't be drawn as it is now. This is how it was before." : "It can't be drawn yet.");
}

async function show() {
  const { file, sheet } = state;
  document.title = `${file}: brant diagram`;
  at("file").textContent = file;
  notice("");
  if (sheet.problem) {
    // The diagrams are still those from before.
    notice("The file can't be read as it is now. This is how it was before.");
    at("drawing").classList.add("old");
    showProblems([sheet.problem]);
    return;
  }
  const diagram = sheet.diagrams.find((one) => one.name === chosen) ?? sheet.diagrams[0];
  chosen = diagram?.name ?? null;
  showTabs(sheet.diagrams);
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
