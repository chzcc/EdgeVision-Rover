import { art, ground, walls, furniture, chair, bag, rover, halo, caption, route, frame } from './room.js'
import { icon } from './icons.js'

const direct = 'M278 319 Q330 274 362 272'
const home = 'M362 272 Q327 322 278 319'
const confirm = ['停稳拍照', '停稳后拍下新照片，确认是椅子旁的红色背包。', null, 'photo']
const finish = ['返航', '现场确认完成，沿安全路线回到起点。', home, 'home']
const rounds = [
  {
    name:'Round A · 首访探索', summary:'第一次进门，小车要先弄清房间里有什么。',
    steps:[
      ['进门', '从空白记忆开始，先看一看周围。'],
      ['探索', '沿着空地探索，发现一把椅子和两个红色背包。', 'M278 319 C155 264 147 230 289 219', 'discover'],
      ['选目标', '对照位置，靠近椅子旁边的那一个。', 'M289 219 Q312 283 362 272', 'lock'],
      confirm, finish,
    ],
  },
  {
    name:'Round B · 复访直达', summary:'记得上次的观察位置，省去盲目重逛，不必每次从零摸索。',
    steps:[
      ['回忆', '保留上次的房间记忆，先找出观察位置。'],
      ['直达', '跳过重新探索，直达上次能看清背包的位置。', direct, 'lock'],
      confirm, finish,
    ],
  },
  {
    name:'Round C · 移位重寻', summary:'背包挪了位置，旧记录只能当作线索。',
    steps:[
      ['回访', '先去上次见过背包的地方。', direct],
      ['复查', '原地停稳，拍一张新照片核对旧位置。', null, 'empty'],
      ['存疑', '这里已经没了。旧记录标为待确认，继续寻找。', null, 'missing'],
      ['重寻', '换到椅子另一侧，发现被挪走的红色背包。', 'M362 272 C405 314 495 307 525 260', 'search'],
      ['拍照', '在新位置停稳，重新拍照确认目标。', null, 'photo'],
      ['返航', '更新背包的位置，安全返回起点。', 'M525 260 C470 305 360 350 278 319', 'home'],
    ],
  },
]

export function scenariosStage(motion) {
  const tabs = document.querySelector('#rounds')
  const canvas = document.querySelector('#round-art')
  const steps = document.querySelector('#steps')
  const play = document.querySelector('#play')
  const subtitle = document.querySelector('#subtitle')
  let round, index, step, previous, elapsed, raf, running, path, length, done
  function button() {
    play.innerHTML = running ? icon('pause')+'暂停' : done ? icon('reset')+'重播' : icon('play')+(elapsed || step ? '继续' : '播放')
  }
  function select(i) {
    cancelAnimationFrame(raf)
    index = i
    round = rounds[i]
    running = done = false
    step = elapsed = 0
    document.querySelector('#synopsis').textContent = round.summary
    for (const [n,tab] of [...tabs.children].entries()) tab.setAttribute('aria-pressed',i === n)
    steps.innerHTML = round.steps.map(([name]) => `<li>${name}</li>`).join('')
    canvas.innerHTML = art(round.name, `${walls}${ground}${furniture}${halo(278,319)}${caption(278,365,'起点')}
      <g id="objects">${chair}${bag(236,204)}${index !== 2 ? bag(401,232) : ''}</g>
      <g id="evidence"></g><g id="trail"></g><g id="marker">${rover(0,0)}</g>`)
    locate(278,319)
    enter()
    button()
  }
  function locate(x,y) {
    canvas.querySelector('#marker').setAttribute('transform',`translate(${x} ${y})`)
  }
  function enter() {
    const [,text,d,action] = round.steps[step]
    subtitle.textContent = text
    for (const [i,li] of [...steps.children].entries()) {
      li.classList.toggle('passed', i < step)
      if (i === step) li.setAttribute('aria-current','step')
      else li.removeAttribute('aria-current')
    }
    const trail = canvas.querySelector('#trail')
    trail.innerHTML = d ? route(d) : ''
    path = trail.firstElementChild
    length = path?.getTotalLength()
    canvas.querySelector('#objects').style.opacity = index === 0 && !step ? 0 : 1
    let evidence = ''
    if (index === 2) {
      if (step < 4) evidence = halo(401,232)
      if (step === 2 || step === 3) evidence += caption(383,174,'旧位置待确认')
      if (step >= 3) evidence += halo(504,234) + bag(504,234)
      if (action === 'empty') evidence += frame(401,232)
    } else if (step && action !== 'discover') evidence = halo(401,232)
    if (action === 'photo' || action === 'home') {
      evidence += index === 2 ? frame(504,234) : frame(401,232)
      evidence += caption(530,113,'新照已确认')
    }
    canvas.querySelector('#evidence').innerHTML = evidence
  }
  function tick(now) {
    elapsed += now - (previous ?? now)
    previous = now
    const progress = Math.min(1, elapsed / (path ? 2600 : 2200))
    if (path && (!motion.matches || progress === 1)) {
      const {x,y} = path.getPointAtLength(length * progress * progress * (3-2*progress))
      locate(x,y)
    }
    if (progress === 1) {
      if (step === round.steps.length - 1) {
        done = true
        running = false
        subtitle.textContent = '小车已回到起点，本回合结束。'
        button()
        return
      }
      step++
      elapsed = 0
      enter()
    }
    raf = requestAnimationFrame(tick)
  }
  function updatePlayback() {
    cancelAnimationFrame(raf)
    previous = null
    if (running && !document.hidden) raf = requestAnimationFrame(tick)
    button()
  }
  document.addEventListener('visibilitychange',updatePlayback)
  play.onclick = () => {
    if (done) select(index)
    running = !running
    updatePlayback()
  }
  rounds.forEach(({name},i) => {
    const tab = document.createElement('button')
    tab.textContent = name
    tab.onclick = () => select(i)
    tabs.append(tab)
  })
  select(0)
}
