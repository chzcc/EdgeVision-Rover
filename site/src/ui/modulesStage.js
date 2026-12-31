import { modules } from '../data/content.js'
import { icon } from './icons.js'
import { art, ground, walls, furniture, chair, bag, rover, halo, caption, route, frame } from './room.js'

function memory() {
  return `<g transform="translate(0 92) scale(1 .8)">
    ${ground}${route('M269 328Q196 240 343 222T490 260')}
    ${caption(578,303,'可通行地面')}</g>
    <g transform="translate(0 10) scale(1 .8)">
      <g opacity=".67">${walls}${ground}</g>
      <g opacity=".78">${furniture}${chair}</g>${caption(578,306,'房间轮廓')}</g>
    <g transform="translate(0 -55) scale(1 .8)">
      <g opacity=".45">${ground}</g>
      ${[[236,204],[401,232],[460,211],[516,266]].map(([x,y]) =>
        `${halo(x,y)}<circle cx="${x}" cy="${y}" r="7" fill="var(--accent)"/>${route(`M${x} ${y}v90`)}`).join('')}
      ${caption(578,303,'物品位置')}</g>`
}

function illustration(i) {
  if (i === 1) return memory()
  const room = walls + ground + furniture
  const target = halo(401,232) + chair + bag(401,232)
  switch (i) {
    case 0:
      return `${room}<path d="M264 290 421 128Q523 159 511 254Z" fill="var(--accent)" opacity=".21"/>
        ${halo(460,211)}${target}${frame(401,232)}
        ${route('M267 304 401 245V211M267 304 463 222V191')}${rover(267,304)}
        ${caption(346,296,'目标距离')}${caption(402,164,'背包')}${caption(492,79,'椅子')}`
    case 2:
      return `${room}<path d="M360 79 664 231 360 383Z" class="unknown"/>
        ${chair}${bag(401,232)}${caption(555,219,'待探索')}
        ${route('M250 306C135 232 242 191 315 233S330 299 391 284')}
        <path d="M391 284 369 207Q426 188 458 249Z" fill="var(--accent)" opacity=".3"/>
        ${halo(391,284)}${caption(425,326,'安全观察点')}${rover(250,306)}`
    case 3:
      return `<g transform="translate(36 67) scale(.9)">${room}
        <g class="discard-soft">${bag(236,204,'#447dde')}${bag(516,266)}</g>
        ${target}<path class="proximity-line" d="M429 228 459 217"/>${rover(267,304)}
        ${caption(236,229,'蓝包 · 已排除','bag-label')}
        ${caption(516,294,'红包 · 远离椅子','bag-label')}
        ${caption(453,250,'靠近椅子','bag-label nearby-label')}</g>
        ${['颜色：红色','物体：背包','位置：椅子旁边'].map((text,i) => `
          <g transform="translate(${158+i*190} 31)"><rect x="-87" y="-21" width="174" height="42" rx="21"
            class="condition-pill"/>${caption(0,6,text,'condition-label')}</g>`).join('')}`
    case 4:
      return `<g transform="translate(-25 70) scale(.72)">${room}${target}${frame(401,232)}
        ${route('M362 277Q344 337 267 304')}${halo(267,304)}${caption(249,356,'起点')}
        <g class="return">${rover(362,277)}</g></g>
        ${['旧记录（仅作线索）','停稳后新画面（现场确认）'].map((text,j) => `
          <g transform="translate(587 ${j ? 249 : 59})">
          <rect x="-121" width="242" height="162" rx="10" fill="var(--surface2)" stroke="var(--rule)"/>
          <g class="${j ? '' : 'discard'}">${bag(0,87)}${j ? frame(0,87) : ''}</g>
          ${caption(0,139,text)}</g>`).join('')}`
  }
}

export function modulesStage() {
  const list = document.querySelector('#module-list')
  const canvas = document.querySelector('#module-art')
  const copy = document.querySelector('.explanation')
  function choose(index) {
    const [name, use, why] = modules[index]
    for (const [i,button] of [...list.children].entries()) button.setAttribute('aria-pressed', i === index)
    canvas.innerHTML = art(name,illustration(index))
    copy.innerHTML = `<h3>${use}</h3><p>${why}</p>`
  }
  modules.forEach(([name], i) => {
    const button = document.createElement('button')
    button.innerHTML = `<b>0${i+1}</b>${name}${icon('arrow')}`
    button.onclick = () => choose(i)
    list.append(button)
  })
  choose(0)
}
