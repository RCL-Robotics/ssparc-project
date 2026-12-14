# SSPARC project page

Static project page of **SSPARC: Stable Streaming Parallel Text-to-Motion Humanoid Robot Controller**, served by
GitHub Pages from the root of this repository (`.nojekyll` turns off Jekyll).

- `index.html`: the page. Content like a plain paper page: the name and title, one sentence, short section names
  (Live simulation, Real robot, Method, Results, Citation), no slogans. Layout after the SuperMimic and BFM-Zero
  project pages. A floating navigation bar; white sections
  alternate with full-width grey bands (`section.band`) whose cards are white.
- `assets/css/style.css`, `assets/js/main.js`: styles; reveal on scroll, videos that play only while visible, live
  text chips and a lane strip synced to the real-robot demo at the top. No build step, no dependencies besides
  Google Fonts.
- `assets/js/stage.js`: text timeline of the real-robot stage demo at the top (its video time is the timeline time).
- `assets/js/typed.js`: the commands of `media/sim_typed_commands.mp4`, the block under the stage demo: a 98 s screen
  recording of commands typed into a text box while the generator and the tracker run in MuJoCo in real time (cropped
  to the simulation view and the text box).
- `assets/js/live_sim.js`, `assets/js/sim_core.js`: the live demo. The tracker runs in the visitor's browser on the
  four generated timelines: MuJoCo 3.11 (WebAssembly, `@mujoco/mujoco`) at 5 ms per physics step, the policy through
  onnxruntime-web at 50 Hz, three.js for rendering. Push buttons and mouse drag apply forces to the robot. Nothing
  heavy loads before the visitor presses Start. Only the onnxruntime-web and three.js JS modules come from jsDelivr
  (exact versions); the page fetches nothing else from other origins, so it also runs under a strict
  Content-Security-Policy (no 'unsafe-eval', connect-src 'self').
- `media/live/`: the training scene and meshes, the four clips with their texts, the int8 policy in two parts, and the
  runtimes: `mujoco-3.11.0.wasm`, `mujoco-3.11.0.js` (MuJoCo's JS glue with its two `new Function` calls replaced by
  closures) and `ort-wasm-simd-threaded-1.31.1.wasm`.
- `media/`: H.264 videos with posters; `img/`: the paper's method figure, shown in Method above two short keyword
  lists.

Append `?static` to the URL to show every section without the scroll animation (for screenshots).
