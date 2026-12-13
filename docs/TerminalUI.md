# Terminal UI (`tether_terminal_ui` + `Tether::UI`)

Tether's ncurses-based terminal UI is split into two layers so
application "views" can be built and unit-tested **without ncurses**:

- **`tether/ui/*`** — toolkit-agnostic models: panel/table/sparkline/
  overlay/dialog/keymap types. Pure C++, no curses dependency.
- **`tether/terminal_ui/*`** — ncurses widgets and screens that render
  those models (and raw `mvprintw` content) to a real terminal.

The component is `tether_terminal_ui` (CMake target of the same name);
it is enabled by default on platforms with ncurses and defines
`TETHER_HAS_TERMINAL_UI` for consumers. Guard UI code with it so
ncurses-less builds still compile.

## Screens — the two top-level shells

### `PanelScreen` — titled multi-tab screen

`terminal_ui/PanelScreen.hpp`. The workhorse for monitoring apps:
a title bar, a tab strip (views selectable via `1-9`, `F1-F12`,
Tab/S-Tab), a captured-log pane, a footer with key hints, and modal
overlays.

```cpp
#include "tether/terminal_ui/PanelScreen.hpp"

Tether::TUI::PanelScreenHooks hooks;
hooks.onTick = [&] { /* ~50 ms: refresh model state */ };
hooks.keyHints = "enter: detail  a: apply";

// Named views appear as tabs:
hooks.views.push_back({.name = "PDO",
    .renderBody = [&](int top, int bottom) { /* draw rows */ },
    .onKey     = [&](int key) { return true; },  // consumed?
    .keyHintsFn = [&] { return "dynamic hints"; }});
hooks.views.push_back({.name = "Limits", /* ... */});

hooks.showLogView = true;   // adds a built-in scrollable Log tab

Tether::TUI::PanelScreen screen("My App — eth0", std::move(hooks));
screen.run(cancel_flag, /*durationSec=*/0.0);   // q/Esc or cancel exits
screen.log().add("line of captured application log");
screen.flash("applied", 3.0);                   // transient footer notice
screen.pushOverlay(std::move(overlay));         // modal overlay stack
```

Key handling order per frame: overlay stack → `wantsKey` pre-claim →
screen keys (tab digits, `?` help overlay, log scroll) → active view's
`onKey` → `hooks.onKey`. `PanelView::wantsKey` lets a view claim keys
**state-conditionally** (e.g. digits while a quicksearch is open) — an
unconditional claim breaks navigation.

### `TreeScreen` — navigable tree + detail pane

`terminal_ui/TreeScreen.hpp`. Left pane is a `TreeView` (expandable
nodes, badges, selection); right pane renders detail via
`TreeScreenHooks::renderDetail`. Used by `esc211_inspect_config`.

```cpp
Tether::TUI::TreeNode root{"devices", { /* children */ }};
Tether::TUI::TreeScreenHooks hooks;
hooks.renderDetail = [&](TUI::TermWindow* w, const TUI::TreeNode& node) {
    TUI::RowWriter rw(static_cast<WINDOW*>(w), 1, 1);
    rw.text("selected: %s", node.label.c_str());
};
hooks.onKey = [&](int key) { /* arrows/enter handled by tree first */ };

Tether::TUI::TreeScreen screen("Device tree", std::move(root), std::move(hooks));
screen.run(cancel);
screen.openLinePrompt({.prompt = "filter: ", .on_commit = ...});
```

`Session::pollKeyDecoded()` (used by both screens) resolves split
CSI/SS3 escape tails — lone ESC still returns `27` for quit handling.

## Models (`tether/ui/*`) — build views without curses

| Header | Contents |
|---|---|
| `Panels.hpp` | `SlaveEntity`, `ISlaveEntityProvider`, `NamedRegister`, `IRegisterReader`, `EntityBrowser`, `TableModel` |
| `EthercatPanels.hpp` | `MasterEntityProvider`, `SdoRegisterReader` — EtherCAT-flavored providers |
| `ChipPanels.hpp` | `DisplayTone`/`DisplayCell`/`DisplayRow`/`DisplayPanel` chip model, `appendBitfieldChips` (`ChipSemantics`: ExpectedSet/ExpectedClear/Mode), `labeledRow`, `formatChips` for ANSI stream output |
| `EntityAdapters.hpp` | `CompositeEntityProvider` (inner provider + callback extra rows), `DispatchingRegisterReader` (predicate routes entity indices) |
| `Sparkline.hpp` | `SparklineHistory<N>` ring buffer + `renderSparkline` (`▁▂▃▄▅▆▇█`) |
| `Overlay.hpp` | `Overlay` model + `OverlayStack`; `DialogButton`/`buttons()`/`wantsClose()`; `MenuOverlay` (vertical action menu on a `TableModel`); `DialogButton` factories in `Dialog.hpp` |
| `Dialog.hpp` | `Dialog` modal: `makeMessageBox` `[ OK ]`, `makeConfirmDialog` `[ Yes ] [ No ]`, `kDialogOk/Yes/No/Cancel` result ids; Left/Right/h/l/Tab move focus, Enter fires, Esc fires `cancel_index` |
| `LineInput.hpp` | `LineInput` single-line editing model (buffer+cursor, arrows/Home/End/Backspace/Delete, Enter→`on_commit`, Esc→`on_cancel`) — modal until `done()` |
| `KeyMap.hpp` | `UI::KeyMap` — key→`{hint, description, handler}` registry driving dispatch, footer hints and `?`-help from one declaration |
| `SelectMenu.hpp`, `Spinner.hpp`, `TextLog.hpp`, `Filter.hpp`, `ChatSession.hpp`, `AgentMonitor.hpp`, `TableModel.hpp` | Supporting models |

## Render widgets (`terminal_ui/*`)

Drawing primitives — every one has a `WINDOW*`-based `w`-prefixed
variant (`wdrawLamp`, `wputStyled`, …) for code rendering into
`TermWindow*`/derived windows:

| Header | Widget |
|---|---|
| `Session.hpp` | ncurses lifecycle + palette; `pollKeyDecoded`; `available()` TTY check |
| `PanelScreen.hpp` / `TreeScreen.hpp` / `TreeView.hpp` | Screens above |
| `LogPane.hpp` | Captured scrollback log (own tab/pane) |
| `EntityBrowserPanel.hpp` / `TablePanel.hpp` | Entity browser and table views |
| `LinePrompt.hpp` | Modal one-line input prompt |
| `OverlayHost.hpp` | Renders `Overlay::buttons()` as centered `[ label ]` row; Esc pops |
| `TextWrap.hpp` | Word-wrap helper |
| `ChipPanel.hpp` / `Chips.hpp` | Boxed flow-wrapped chip panels (adaptive 1/2/4-col grid) / inline per-row chips |
| `Box.hpp` | UTF-8 box-drawing primitives, `drawKeyValueBox`, `drawBoxedLines` |
| `Gauge.hpp` | `drawGauge` `[###....]` utilization bar (green/yellow/red), `drawRangeTrack` |
| `AnsiLine.hpp` | `renderAnsiLine` (ANSI SGR → curses colors), `utf8Cols`/`utf8Trunc` |
| `StyledText.hpp` | `putStyled`/`putPair`, `AttrScope`/`WAttrScope`, `Span`/`putSpans` — see include-order caveat below |
| `StatusBar.hpp` | `drawStatusBar(y, left, right, width)` — anchored `BarSeg` segments |
| `Lamp.hpp` | `drawLamp` with `LampState{Off,On,Unknown}` and styles `kLampDots`/`kLampTags`/`kLampDigits`/`kLampBits`/`kLampSquares` |
| `HexView.hpp` | `drawHexLine` — `hh` byte dump with per-field highlighting |
| `Sparkline.hpp` | `drawSparkline` |
| `RowWriter.hpp` | Sequential top-to-bottom window writer — replaces `int row = top; mvwprintw(win, row++, ...)`; `put`/`text`/`styled`/`spans`/`lamp`/`rule`, `columnSplit`, `remaining()`/`fits()` clipping |
| `AgentMonitorScreen.hpp`, `ChatScreen.hpp` | App-specific screens |

## Include-order caveat (important)

`<ncurses.h>` `#define`s `OK`, `ERR`, `timeout`, … which collide with
identifiers in Tether headers (e.g. `HALTypes`' `enum class
Error::OK`). Widget headers that render via curses calls must be
included **after** `<clocale>` + `<ncurses.h>`, and all framework
headers before it:

```cpp
// standard headers, then Tether/framework headers, then:
#include <clocale>
#include <ncurses.h>
#include "tether/terminal_ui/StyledText.hpp"   // curses-rendering widgets LAST
```

Widget headers only use `mvprintw`-family calls so they still compile
in TUs that `#undef ERR` — but `mvaddnstr`/`mvaddch` expand
`wmove()==ERR` internally and would fail there; follow the pattern in
`examples/beckhoff_tui.cpp`.

## Threading / realtime notes

- Screens own the terminal on the calling thread; run `screen.run()`
  on the UI thread and push state updates from other threads through
  your model (the screens redraw ~20 fps).
- `TerminalBase::pdoIoLock()` (Beckhoff drivers) is a
  priority-inheriting mutex — the cyclic thread waits ~20 µs for it
  before skipping the exchange, so keep critical sections short.

## Consumers in-tree

- `examples/esc211_inspect_config.cpp` — `TreeScreen` device inspector
- `examples/esc211_fsoe_monitor.cpp`, `esc211_fsoe_blackchannel.cpp` —
  `PanelScreen` tabs: chip-panel RSAP grid, gauge Limits view,
  composite Entities view, LogPane
- `examples/beckhoff_tui.cpp`, `beckhoff_output_toggle.cpp` —
  `TreeScreen`/`PanelScreen` device UIs
- `examples/controlme_ui_backend.cpp` — UI backend example

## See also

- [IO Protocol](IOProtocol.md) — the machine-control surface these UIs
  visualize
- [Web Interface](WebInterfaceContract.md) — the browser-based
  alternative to the TUI
- [Servo Magician](ServoMagician.md) / [IOProtocolServoTest](IOProtocolServoTest.md)
