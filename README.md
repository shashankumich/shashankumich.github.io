# shashankumich.github.io

My personal site. Plain HTML, CSS and JavaScript with no build step: edit, push, and GitHub Pages updates.

- `index.html`: all the text. To add a paper, copy an existing entry.
- `css/style.css`: colors are the variables at the top, for light and dark.
- `js/estimator.js`: the extended Kalman filter and simulated aircraft behind the radar demo.
- `js/main.js`: the demo's drawing and controls, and the theme button.

```bash
python3 -m http.server 4173      # preview at http://localhost:4173
node --test test/*.test.js       # check the filter
```
