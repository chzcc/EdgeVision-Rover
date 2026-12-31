import { parts } from '../data/content.js'
import { icon, iconButton } from '../ui/icons.js'
import { fallbackGraphic } from './fallbackGraphic.js'

const clamp = (n, min, max) => Math.min(max, Math.max(min, n))
const presets = { 主视角:[.702,.405], 侧面:[Math.PI/2,.2], 背面:[Math.PI,.32], 俯视:[0,1.568] }

function dial() {
  const ticks = Array.from({ length:180 }, (_,i) => {
    const length = i % 15 === 0 ? 13 : i % 5 === 0 ? 8 : 4
    return `<path transform="rotate(${i*2})" d="M0-236v${length}"/>`
  })
  return `<svg viewBox="-260 -260 520 520" fill="none" stroke="currentColor">
    <circle r="239"/><circle r="217" stroke-dasharray="3 6"/><circle r="166" stroke-dasharray="2 5"/>
    <path d="M-259 0h518M0-259v518" stroke-dasharray="4 5"/>
    <g opacity=".9">${ticks.join('')}</g>
    <path d="M0-242v16M0 242v-16M242 0h-16M-242 0h16" stroke="var(--accent)" stroke-width="2"/>
    <g text-anchor="middle" stroke="none" fill="currentColor" font-size="10">
      <text y="-247">0°</text><text x="250" y="-6">90°</text><text y="256">180°</text><text x="-248" y="-6">270°</text>
    </g>
  </svg>`
}

function leaders(layer) {
  const svg = layer.querySelector('svg')
  svg.innerHTML = parts.map(() => '<g><path/><circle r="6"/><circle r="2.8"/></g>').join('')
  const tags = parts.map(({id, label}, i) => {
    const tag = document.createElement('button')
    tag.dataset.part = id
    tag.innerHTML = `<b>0${i+1}</b> ${label}`
    layer.append(tag)
    return { id, tag, line:svg.children[i] }
  })
  let width, height
  function resize(w,h) {
    width = w
    height = h
    for (const entry of tags) entry.size = entry.tag.offsetWidth
  }
  function place(points, selected) {
    if (layer.classList.contains('off')) return
    for (const entry of tags) entry.point = points[entry.id]
    const sorted = [...tags].sort((a,b) => a.point[0] - b.point[0])
    for (const right of [false,true]) {
      const pair = sorted.slice(right ? 2 : 0, right ? 4 : 2).sort((a,b) => a.point[1] - b.point[1])
      pair.forEach(({tag, line, id, size, point}, i) => {
        const x = clamp(point[0], 7, width-7)
        const y = clamp(point[1], 7, height-7)
        const left = right ? width-size-3 : 3
        const bottom = selected && !right && width > 450 ? height - 180 : height - 32
        const lowerLeftCamera = i === 1 && !right && id === 'camera'
        const lowerTop = lowerLeftCamera && width <= 450
          ? Math.max(y - 44, height*.35)
          : Math.max(y + 50, height*(lowerLeftCamera ? .87 : .73))
        const top = i ? Math.min(lowerTop, bottom) : clamp(y - 86, 6, height*.17)
        tag.style.transform = `translate(${left}px,${top}px)`
        const start = left + (right ? size-19 : 19)
        const base = top + 29
        const elbow = clamp(x + (right ? 1 : -1) * Math.abs(base-y)*.69,
          Math.min(x,start), Math.max(x,start))
        line.firstElementChild.setAttribute('d', `M${start} ${base}H${elbow}L${x} ${y}`)
        for (const dot of [line.children[1],line.children[2]]) {
          dot.setAttribute('cx', x)
          dot.setAttribute('cy', y)
        }
        line.classList.toggle('active', selected === id)
      })
    }
  }
  return { resize, place }
}

export async function roverStage(motion) {
  const stage = document.querySelector('#hardware')
  const host = stage.querySelector('#model')
  const note = stage.querySelector('aside')
  const labels = stage.querySelector('#labels')
  const views = stage.querySelector('#views')
  const tools = stage.querySelector('#tools')
  const tags = leaders(labels)
  stage.querySelector('#dial').innerHTML = dial()
  stage.querySelector('#parts').innerHTML = parts.map(p =>
    `<button data-part="${p.id}">${icon(p.id)} ${p.chip}</button>`).join('')
  views.innerHTML = Object.keys(presets).map(name => `<button>${name}</button>`).join('')

  const initial = { yaw:presets.主视角[0], pitch:presets.主视角[1], explosion:0, zoom:1, selected:null }
  const goal = { ...initial }
  const current = { ...initial }
  let preset = '主视角', spin = !motion.matches, expanded = false, annotated = true
  let renderer, graphic, w, h, raf, last, phase = 0, visible = true
  function expand() {
    expanded = !expanded
    stage.classList.toggle('expanded', expanded)
    document.body.classList.toggle('inspecting', expanded)
    for (const el of document.querySelectorAll('header, .intro, .index, .summary, .chapter, footer')) {
      el.inert = expanded
    }
    if (expanded) stage.scrollTop = 0
    else buttons.expand.focus({preventScroll:true})
    sync()
  }
  function stop() {
    if (spin) goal.yaw = current.yaw
    spin = false
    phase = 0
  }
  function select(id) {
    stop()
    goal.selected = goal.selected === id ? null : id
    goal.zoom = goal.selected ? 1.18 : 1
    if (goal.selected) {
      const yaw = { camera:.41, lidar:1.94, compute:.74, chassis:1.08 }[id]
      goal.yaw = yaw + Math.round((current.yaw-yaw)/(2*Math.PI)) * 2*Math.PI
      goal.pitch = { camera:.24, lidar:.38, compute:.96, chassis:.28 }[id]
      preset = null
      const p = parts.find(item => item.id === id)
      note.innerHTML = `<button title="关闭" aria-label="关闭">${icon('close')}</button>
        <strong>${p.title}</strong><p>${p.use}</p><ul>${p.points.map(point => `<li>${point}</li>`).join('')}</ul>`
      note.querySelector('button').onclick = () => select(id)
    } else if (id) {
      preset = '主视角'
      goal.yaw = initial.yaw + Math.round((current.yaw-initial.yaw)/(2*Math.PI)) * 2*Math.PI
      goal.pitch = initial.pitch
    }
    sync()
  }
  function reset() {
    Object.assign(goal,initial)
    phase = 0
    spin = !motion.matches
    preset = '主视角'
    annotated = true
    sync()
  }
  const actions = {
    expand: () => expand(),
    labels: () => { annotated = !annotated },
    explode: () => { goal.explosion = 1 - goal.explosion; goal.zoom = 1; goal.selected = null },
    spin: () => { if (spin) stop(); else spin = true },
    plus: () => { goal.zoom = Math.min(1.75,goal.zoom + .15) },
    minus: () => { goal.zoom = Math.max(.7,goal.zoom - .15) },
    reset,
  }
  const buttons = {}
  for (const [key, action] of Object.entries(actions)) {
    const btn = document.createElement('button')
    btn.onclick = () => { action(); sync() }
    tools.append(btn)
    buttons[key] = btn
  }

  function sync() {
    note.hidden = !goal.selected
    labels.classList.toggle('off', !annotated)
    for (const el of stage.querySelectorAll('[data-part]')) {
      el.setAttribute('aria-pressed', el.dataset.part === goal.selected)
    }
    for (const el of views.children) el.setAttribute('aria-pressed', el.textContent === preset)
    const titles = {
      expand: expanded ? '还原舞台' : '展开全宽舞台', labels: annotated ? '隐藏引导标注' : '显示引导标注',
      explode: goal.explosion ? '装配还原' : '爆炸拆解', spin: spin ? '暂停自动旋转' : '开启自动旋转',
      plus:'放大', minus:'缩小', reset:'重置视角',
    }
    for (const [key, title] of Object.entries(titles)) {
      iconButton(buttons[key], key === 'expand' && expanded ? 'shrink' : key, title)
    }
    buttons.spin.setAttribute('aria-pressed', spin)
    buttons.explode.setAttribute('aria-pressed', !!goal.explosion)
    buttons.plus.disabled = goal.zoom >= 1.75
    buttons.minus.disabled = goal.zoom <= .7
    if (graphic) resize()
    schedule()
  }
  stage.addEventListener('click', event => {
    const part = event.target.closest('[data-part]')
    if (part) select(part.dataset.part)
  })
  views.onclick = event => {
    if (!event.target.matches('button')) return
    stop()
    preset = event.target.textContent
    const [yaw,pitch] = presets[preset]
    goal.yaw = yaw + Math.round((current.yaw-yaw)/(2*Math.PI)) * 2*Math.PI
    goal.pitch = pitch
    select(null)
  }
  function rotate(dx,dy) {
    if (spin || preset) {
      stop()
      preset = null
      sync()
    }
    goal.yaw -= dx * .009
    goal.pitch = clamp(goal.pitch + dy * .009, .046, 1.568)
    schedule()
  }
  let drag
  host.onpointerdown = event => {
    if (!renderer || !event.isPrimary || event.button !== 0) return
    host.focus({preventScroll:true})
    host.setPointerCapture(event.pointerId)
    drag = { x:event.clientX, y:event.clientY, moved:false }
  }
  host.onpointermove = event => {
    if (!drag || !event.isPrimary) return
    const dx = event.clientX-drag.x, dy = event.clientY-drag.y
    if (!drag.moved && Math.hypot(dx,dy)<4) return
    rotate(dx,dy)
    drag = { x:event.clientX, y:event.clientY, moved:true }
  }
  host.onpointerup = event => {
    if (drag && !drag.moved && event.isPrimary) {
      const rect = host.getBoundingClientRect()
      select(renderer.pick((event.clientX-rect.left)/w, (event.clientY-rect.top)/h) || null)
    }
    drag = null
  }
  host.onlostpointercapture = () => { drag = null }
  stage.onkeydown = event => {
    const delta = { ArrowLeft:[-10,0], ArrowRight:[10,0], ArrowUp:[0,10], ArrowDown:[0,-10] }[event.key]
    if (renderer && delta) {
      event.preventDefault()
      rotate(...delta)
    }
  }
  document.addEventListener('keydown', event => {
    if (event.key === 'Escape' && expanded) expand()
  })

  function resize() {
    w = host.clientWidth
    h = host.clientHeight
    if (!w || !h) return
    tags.resize(w,h)
    renderer?.resize(w,h)
    if (graphic) {
      const s = Math.min(w/800,h/540)
      tags.place(Object.fromEntries(Object.entries(graphic).map(([id,[x,y]]) =>
        [id,[w/2+(x-400)*s,h/2+(y-270)*s]])),goal.selected)
    }
    schedule()
  }
  function schedule() {
    if (!raf && renderer && !document.hidden && visible && w && h) raf = requestAnimationFrame(frame)
  }
  function frame(time) {
    raf = null
    const dt = last ? Math.min(.05, (time-last)/1000) : 0
    const blend = motion.matches || !last ? 1 : 1-Math.exp(-dt*9)
    last = time
    if (spin) phase += dt*.38
    for (const key of ['yaw','pitch','zoom','explosion']) {
      const end = goal[key] + (key === 'yaw' ? Math.sin(phase)*.105 : 0)
      current[key] += (end-current[key])*blend
      if (Math.abs(end-current[key]) < .0001) current[key] = end
    }
    current.selected = goal.selected
    tags.place(renderer.draw(current,motion.matches ? 0 : dt,blend),goal.selected)
    if (!motion.matches || spin) schedule()
  }
  function visibility() {
    if (document.hidden || !visible) {
      cancelAnimationFrame(raf)
      last = raf = null
    } else schedule()
  }
  motion.addEventListener('change', () => { if (motion.matches) stop(); sync() })
  document.addEventListener('visibilitychange', visibility)
  new IntersectionObserver(([entry]) => { visible = entry.isIntersecting; visibility() }).observe(host)
  new MutationObserver(schedule).observe(document.documentElement, {attributes:true, attributeFilter:['data-theme']})
  new ResizeObserver(resize).observe(host)
  sync()
  try {
    const { renderRover } = await import('./renderRover.js')
    renderer = renderRover(host)
  } catch (error) {
    console.warn('三维预览不可用，显示静态概念图。', error)
    graphic = fallbackGraphic(host)
    host.setAttribute('aria-label','小车静态概念图')
    stage.classList.add('fallback')
    stage.querySelector('.hint').textContent = '静态概念图 · 点击部件查看作用'
    for (const key of ['explode','spin','plus','minus','reset']) buttons[key].hidden = true
    sync()
  }
  resize()
}
