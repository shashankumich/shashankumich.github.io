# shashankumich.github.io

My personal site. Plain HTML, CSS and JavaScript with no build step: edit, push, and GitHub Pages updates.

- `index.html`: all the text. To add a paper, copy an `<article>` in the Papers section and add the paper to `papers.bib`.
- `css/style.css`: colors are the variables at the top, for light and dark.
- `js/estimator.js`: the extended Kalman filter and simulated aircraft behind "Fly it yourself".
- `js/main.js`: the demo's drawing and controls, and the theme button.
- `data/flights.json`: recorded flights for "Compare filters" (positions only).
- `video/research.mp4`, `images/video.jpg`: the 30-second video and its cover.
- `images/preview.png`: the picture shown when the link is shared.

```bash
python3 -m http.server 4173      # preview at http://localhost:4173
node --test test/*.test.js       # check the filter, and that the page's claims match its data
```
