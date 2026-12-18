# HTML pages: how they are made

The project's documentation pages: one project page and one page per study. All of them share
`docs/style.css` and `docs/site.js` and are plain HTML. There is no build step and no generator,
except for the blocks noted under *Generated blocks*. Open them in a browser.

## The pages

| Site bar | File | Content |
|---|---|---|
| Conversores (home) | `docs/index.html` | platform, one leg, interleaving, loop map (block diagram linking every page) |
| GSSAM | `Matlab/plant_models/docs/gssam.html` | GSSAM derivation, exact step, order, validation |
| Observers | `Matlab/observers/docs/index.html` | estimators the controller runs, filter study, identification |
| Current Control Laws | `Matlab/converter_control/docs/index.html` | the loop and the leg model, one card per controller (link to its page), what the laws share, the best of each compared, firmware code |
| (not in the bar) | `Matlab/converter_control/docs/pi.html`, `fblin.html`, `model_free.html` | one page per controller: derivation, gains, plots and tables of every variation (`pi_study.m`, `fblin_study.m`, `model_free_study.m`); opened from the cards of Current Control Laws |
| Generation Subsystem | `Matlab/generation_system/docs/index.html` | rectified AC sources: average models vs switching circuit |
| Load Identification | `Matlab/observers/docs/load_id.html` | load models, load-current regression, Adam / Kalman identification |
| (not in the bar) | `Matlab/observers/docs/experiments.html` | offline observer experiments; unlinked from the others for now (user, 2026-12-08) |
| (not in the bar) | `Matlab/plant_models/docs/sossam.html` | second-order averaged model (Huang et al. 2025) vs the GSSAM; linked from the GSSAM page's notes |
| (not in the bar) | `Matlab/plant_models/docs/dcm.html` | DCM modelling study: exact switched model and the GSSAM with conduction intervals vs Simscape (buck, boost, Bidirectional) |
| (not in the bar) | `Matlab/plant_models/docs/triangle.html` | Triangle model: averaged states with the period's shapes in the output map (CCM, DCM), the plant `"Triangle"`; linked from the GSSAM and DCM pages |
| (not in the bar) | `Matlab/plant_models/docs/index.html` | plant benchmark: run time and accuracy of every plant of `simulate_converter` on every case of `model_cases`; linked from the GSSAM, DCM and Triangle pages |
| (not in the bar) | `docs/signal_conditioning.html` | empty skeleton: sensors, op-amp / RC conditioning, ESP32, PWM generation (to write) |

The site bar is the same in every page, in this order (user, 2026-12-08): Conversores, GSSAM,
Observers, Current Control Laws, Generation Subsystem, Load Identification. The current page's link
gets `class="on"`. Each page uses relative paths from its own folder. When you add, rename or remove a
page, update the bar in **every** page. Also update the table above, `CLAUDE.md`, and the block
diagram of `docs/index.html#studies` if the page has a block there.

## Page skeleton

Copy the head, site bar, hero and closing lines of an existing remade page (the load ID page is the
shortest):

- `<head>`:
  - `<title data-en="…" data-pt="…">`;
  - `style.css`;
  - `site.js` loaded in `<head>`, without `defer`, so the language and theme are set before drawing;
  - MathJax 3 with the `\( \)` and `\[ \]` delimiters, when the page has math.
- `<body class="wide">`.
- `.sitebar`.
- `header.hero`: an `h1`, one paragraph per language, and `.stats` with 3–4 key numbers. Each number
  comes from a result on the page, never a placeholder.
- `div.page`, containing:
  - `nav.toc`: the side contents, with `p.ttl` and one link per section. Sub-entries use
    `class="sub"`; a sub-entry that opens a tab uses `onclick="document.querySelector('[data-pane=…]').click()"`;
  - `<main>` with the sections.
- `<div class="lightbox" id="lb"><img alt=""></div>`: clicking any figure opens it full screen.
- Page scripts (interactive plots) last, inside `ready(() => …)` from `site.js`.

## Bilingual: English and Brazilian Portuguese in one file

- Every visible text is written twice: `<p lang="en">` + `<p lang="pt-BR">`, or
  `<span lang="en">…</span><span lang="pt-BR">…</span>` inside one element (headings, table cells,
  buttons, captions, callout titles). `style.css` hides the language not chosen. The default is the
  browser's language; the EN | PT-BR button keeps the choice for every page.
- A table whose cells are text written per language (two tables, one per language) needs `lang` on the
  `<table>` itself (`<table lang="en">`), or both show.
- Equations, figures, tables of numbers, code, file names and references are written once, shared
  by both languages.
- Portuguese uses decimal commas and DD/MM/YYYY dates in the text. Code, file names and the numbers
  inside tables keep the English format.
- No text is left in one language only. Check with a regex over `<main>` that drops the `pt-BR`
  parts and lists leftover text in elements without `lang`. The exception is generated blocks (below).
- Docs and comments are in English (`CLAUDE.md`); the Portuguese text is a translation, never a
  separate version with other content.

## Didactic content

- **Derive, don't drop formulas.** Each study section is a numbered `h2` (`<span class="step">N</span>`)
  with a lead paragraph (`p.lead`) and a `.card.derive` made of `.st` steps. Each step has a bold
  first phrase saying what is done, one or two sentences, and the equation in `div.eq`.
- A derivation that continues in a second card resets the counter: `style="counter-reset: step N"`.
- A card that opens a page: `.bcard` (header band `.top`, `.body`, a `.btn` link at the bottom), in a `.grid.g3w` (Current Control Laws).
- Put the text beside its derivation or figure (`.split`; `.l60` / `.r60` for uneven columns). Use the
  side column for callouts (`.callout`, `.callout.ok`, `.callout.warn`) that say *why* or *watch out*.
- Equations must fit their column. Split long ones into several `\[ \]` lines, or use `aligned`.
  Never put English words inside an equation (`\text{load on HV}` only for short labels); write them
  in the bilingual text.
- Only claims you checked go on the page. A numerical claim comes from a result in the repository,
  with its `results/...` folder named. Write an unverified cause as "cause not checked". Don't
  rephrase a hypothesis into a fact, and don't invent a mechanism to explain a number.
- Cite sources as `[<a href="#refN">N</a>]` at the step that uses them. The `#references` section is
  a numbered list with a DOI or arXiv link where one exists. Don't cite a source you can't name
  exactly; say what the code does instead.
- History (earlier designs, superseded runs) goes in `details.fold` with a `.body`, dated, so the main
  text describes the current state only.

## Results, tabs and figures

- Keep every number and figure a study produced; a remake rewrites the text, not the results.
- MATLAB figure labels use TeX: `\varphi` is not supported (shows as text); use `\phi`.
- Figures live in the study's `docs/img/`. They are made by the study's MATLAB scripts (for example
  `current_control_test.m` with `docs = true`), not edited by hand. Put several figures in a
  `.grid.figs`, two per row, never one narrow column.
- Variants (source, rate, sampling) use the shared widgets of `site.js`:
  - `.tabs` with `button[data-pane]`, plus `.pane` elements with those ids;
  - `.switch[data-key]` with `button[data-value]`;
  - `img[data-src="…{key}…"]` for figures, and `[data-show="key=value"]` for tables or text.
- Tables: `th.num` / `td.num` for right-aligned numbers, units in the header, and the same rows in
  every variant.

## Interactive plots

- Optional, at most one or two per page, and only where moving a parameter teaches something: the
  Fourier truncation (GSSAM), the step response vs gains (control), the per-signal Kalman lag
  (observers), the load identification (load ID), V(I) of the rectifier (generation), interleaving
  (home).
- Markup: a `.card.widget` containing:
  - `.ctl` with labelled `input[type=range]` / `select` / checkbox controls, each with a `<b id>` value
    readout;
  - a `<canvas>` with an `aria-label`;
  - a `.readout` row;
  - a `p.muted` caption saying exactly what is computed.
- Code: plain JavaScript, no libraries.
  - Use the page's colours through `getComputedStyle(…).getPropertyValue('--accent' | '--text' |
    '--muted' | '--line' | '--amber')`, so night mode works.
  - Redraw on `input`, on `resize`, and through a `MutationObserver` on `data-lang` / `data-theme` of
    `<html>`.
  - Use decimal commas in Portuguese (`fmt` helper).
- Reproduce the code's algorithm and its real parameters (cite the function, e.g.
  `kf_predict_states`, `load_id_update`). Check the plot against a number the study reports (for
  example the 3–4 ms lag of the firmware Kalman filter), in Python or in the browser, before
  publishing it.
- Random noise uses a fixed seed (mulberry32 + Box-Muller), so the plot does not change between
  redraws.

- Closed-loop runs (control pages): `<div id="ct"></div>` + a data file + `converter_control/docs/tests_widget.js`, which builds the
  switches, the plot and the table (`window.CT_PICK`: the runs shown first). The data files (`tests_data.js`, `pi_data.js`, `fblin_data.js`,
  `model_free_data.js`) are written by `current_control_test.m` / the studies with `docs = true`.

## Generated blocks

- Some blocks are written by MATLAB between markers and must not be edited by hand. Leave them
  intact when rewriting a page, including their language.
- The only one so far is `<!-- scorecard:begin -->` … `<!-- scorecard:end -->` in the Observers page,
  written by `converter_control/tools/filter_scorecard.m`. It is English only.

## Checking a page

The minimum before reporting a page as done:

1. Balanced tags: count `<div`, `<section`, `<span`, `<table`, `<p` against their closing tags.
2. Render in headless Chrome, English light and Portuguese dark:

   ```bash
   S=<scratch dir>; cd <page dir>
   sed "s|<head>|<head><base href=\"file://$PWD/\"><script>localStorage.setItem('lang','pt');localStorage.setItem('theme','dark')</script>|" index.html > $S/p.html
   google-chrome --headless=new --disable-gpu --hide-scrollbars --window-size=1600,4000 \
       --virtual-time-budget=12000 --screenshot=$S/p.png file://$S/p.html
   ```

   - To render a few sections only, add `<style>main section:not(#a):not(#b){display:none}</style>`.
   - To open a tab, add `addEventListener('load',()=>setTimeout(()=>document.querySelector('[data-pane=…]').click(),300))`.
   - Crop with PIL (numpy is not installed).
3. Look at every screenshot. Check that:
   - no equation runs past its card;
   - no label overflows its box;
   - the step numbers continue across cards;
   - the plots draw in both themes.
4. Check the links: site bar, `#anchors` into other pages (the anchor ids must exist), and `img`
   paths.
5. New files under `Matlab/` are added to the MATLAB project (`addFile`), so that
   `runChecks(currentProject)` passes. Files under `docs/` are outside the project.
6. Log the change in `progress.md`, move the item from `task_plan.md` to `task_plan_completed.md`, and put untested parts (tabs or
   rates not opened) in the reply.

## Keeping pages current

- A change in the code or results updates its page in the same piece of work (`CLAUDE.md`): numbers,
  tables, figures and the default settings the text quotes.
- A page name or anchor change updates every page that links to it; `grep -rn` the old name over
  `docs/` and `Matlab/*/docs/`.
