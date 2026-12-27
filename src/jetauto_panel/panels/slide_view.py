#!/usr/bin/env python3
# encoding: utf-8
"""A strip of small previews on the left, the chosen view large beside it, like the slides of a presentation program.
On the right, a side bar for whatever belongs to the view.

    slides = SlideView(titles=['A', 'B'], previews=[small_a, small_b], views=[large_a, large_b])
    slides.param.watch(lambda event: print(event.new), 'selected')

A click on a preview chooses its view. All views stay in the page, only the chosen one is displayed. A preview is only
looked at: it gets no clicks. The strip and the side bar scroll if the window is too low, and each can be closed with
the handle beside it, so that the view gets the room.

    python -m jetauto_panel.panels.slide_view        # demo on port 22224
"""
import panel as pn
import param
from panel.custom import Children, JSComponent

pn.extension()


class SlideView(JSComponent):
    titles = param.List(default=[], item_type=str)
    previews = Children(doc='one small object per view')
    views = Children(doc='one large object per view')
    selected = param.Integer(default=0, bounds=(0, None))
    side = Children(doc='objects of the side bar, one above the other; none = no side bar')
    strip_width = param.Integer(default=250, constant=True, doc='pixels')
    side_width = param.Integer(default=450, constant=True, doc='pixels')
    strip_open = param.Boolean(default=True)
    side_open = param.Boolean(default=True)
    view_height = param.String(default='calc(100vh - 90px)', doc='CSS height of strip, view and side bar, each scrolls')

    _esm = """
    export function render({ model }) {
      const make = (css, text) => {
        const e = document.createElement("div")
        e.style.cssText = css
        if (text) e.textContent = text
        return e
      }
      const root = make("display:flex; width:100%; gap:10px; height:" + model.view_height)
      const strip = make("flex:0 0 " + model.strip_width + "px; overflow-y:auto; overflow-x:hidden")
      const stage = make("flex:1; min-width:0; overflow:auto")
      stage.setAttribute("data-keyboard-area", "")        // keyboard control covers this, not the whole window
      const side = make("flex:0 0 " + model.side_width + "px; overflow:auto")
      // the handle between a bar and the view: closes and opens the bar
      const handle = (name, param, open, closed) => {
        const b = document.createElement("button")
        b.style.cssText = "flex:0 0 18px; padding:0; border:1px solid #ccc; border-radius:4px; background:#f2f2f2; color:#444; cursor:pointer; font:14px sans-serif"
        b.addEventListener("click", () => { model[param] = !model[param] })
        const look = () => {
          b.textContent = model[param] ? open : closed
          b.title = (model[param] ? "Close " : "Open ") + name
          b.setAttribute("aria-label", b.title)
          b.setAttribute("aria-expanded", model[param] ? "true" : "false")
        }
        model.on(param, look)
        look()
        return b
      }
      root.append(strip, handle("the previews", "strip_open", "\u25c2", "\u25b8"), stage)

      const sides = model.get_child("side")
      if (sides.length) {
        side.append(...sides)
        root.append(handle("the side bar", "side_open", "\u25b8", "\u25c2"), side)
      }
      function fold() {
        strip.style.display = model.strip_open ? "block" : "none"
        side.style.display = model.side_open ? "block" : "none"
        requestAnimationFrame(() => window.dispatchEvent(new Event("resize")))
      }
      model.on("strip_open", fold)
      model.on("side_open", fold)
      fold()

      const previews = model.get_child("previews")
      const views = model.get_child("views")
      const slides = previews.map((child, i) => {
        const slide = make("position:relative; margin:0 2px 10px 0; border:3px solid transparent; border-radius:6px; cursor:pointer")
        slide.setAttribute("role", "button")
        slide.setAttribute("aria-label", model.titles[i] || "")
        slide.tabIndex = 0
        const title = make("font:bold 13px sans-serif; padding:2px 4px", model.titles[i] || "")
        const picture = make("overflow:hidden; pointer-events:none")
        picture.append(child)
        slide.append(title, picture)
        const choose = () => { model.selected = i }
        slide.addEventListener("click", choose)
        slide.addEventListener("keydown", (e) => { if (e.key === "Enter" || e.key === " ") { e.preventDefault(); choose() } })
        strip.append(slide)
        return slide
      })
      const pages = views.map((child) => {
        const page = make("")
        page.append(child)
        stage.append(page)
        return page
      })

      function show() {
        pages.forEach((page, i) => { page.style.display = i === model.selected ? "block" : "none" })
        slides.forEach((slide, i) => {
          slide.style.borderColor = i === model.selected ? "#2f7fd6" : "transparent"
          slide.setAttribute("aria-pressed", i === model.selected ? "true" : "false")
        })
        // what was hidden has no size yet: tell it to measure itself
        requestAnimationFrame(() => window.dispatchEvent(new Event("resize")))
      }
      model.on("selected", show)
      show()
      return root
    }
    """

    def __init__(self, **params):
        params.setdefault('sizing_mode', 'stretch_width')
        super().__init__(**params)


def demo():
    names = ['First', 'Second', 'Third', 'Fourth', 'Fifth']
    box = lambda name, w, h: pn.pane.HTML(f'<div style="height:{h}px;background:#56616e;color:white;font:24px sans-serif">'
                                          f'{name}</div>', width=w, height=h)
    return SlideView(titles=names, previews=[box(n, 230, 150) for n in names],
                     views=[box(n + ', large', 640, 400) for n in names], side=[box('side bar', 300, 200)])


if __name__ == '__main__':
    pn.serve(demo, port=22224, allow_websocket_origin=['*'])
