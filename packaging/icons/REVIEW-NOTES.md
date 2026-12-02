# Icon review notes (2026-12-02)

Review of `ed21c51` (Concept A, Laser-Scanned Cube). The concept, sizes (16-256 in every `.ico`),
small-size optical variants and SVG/PNG consistency are good; `make_icon.py` reproduces every PNG
and ICO byte for byte. Please work on these three points (only files in `packaging/icons/`):

1. **Project vs bundle icons look the same at 16-32 px.** In Explorer's list/details views
   `scancraft-project.ico` and `scancraft-bundle.ico` both reduce to the same blue bar (the dots vs
   line difference disappears). Give them a difference that survives 16 px, e.g. a different bar
   colour, or a box / zip shape for the bundle (it is a ZIP of the project). Check the 16, 24 and
   32 px frames on a light and a dark background.
2. **The symbolic icon is pure white** (`svg/scancraft-symbolic.svg` and the Linux copy). Where it
   is not recoloured (KDE, some file managers) it vanishes on light backgrounds. Use the usual dark
   grey (`#2e3436`, GNOME's symbolic colour); GTK recolours it anyway.
3. **`make_icon.py` writes text files with CRLF on Windows**, so regenerating marks 15 SVG /
   `.desktop` / `.xml` files as changed although only the line endings differ. Write them with
   `newline="\n"` (or `write_bytes`), so a regeneration on any OS leaves the tree clean.

Done in this branch by the reviewer (no need to touch): the installer now uses the setup, record,
mock, project and bundle icons (`packaging/windows/scancraft.iss`, `build_release.ps1`), and the
in-app top-bar logo (`kit::brand_mark`) draws the new mark.

When done: regenerate with `python packaging/icons/make_icon.py`, check `git status` is clean after a
second run, commit (author `Pixelplanet <Pixelplanet@users.noreply.github.com>`, trailer as in
AGENTS.md) and push this branch. Delete this file in your last commit.
