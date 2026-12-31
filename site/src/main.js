import './styles/tokens.css'
import './styles/main.css'
import { icon, iconButton } from './ui/icons.js'
import { modulesStage } from './ui/modulesStage.js'
import { scenariosStage } from './ui/scenariosStage.js'
import { roverStage } from './scene/roverStage.js'

const root = document.documentElement
const theme = document.querySelector('#theme')
const motion = matchMedia('(prefers-reduced-motion: reduce)')

function updateTheme() {
  const dark = root.dataset.theme === 'dark'
  iconButton(theme, dark ? 'sun' : 'moon', dark ? '切换浅色主题' : '切换深色主题')
}
theme.onclick = () => {
  root.dataset.theme = root.dataset.theme === 'dark' ? 'light' : 'dark'
  try { localStorage.setItem('rover-theme', root.dataset.theme) } catch {}
  updateTheme()
}
updateTheme()
document.querySelectorAll('[data-icon]').forEach(el => el.innerHTML = icon(el.dataset.icon))

const links = [...document.querySelectorAll('nav a')]
const sections = links.map(link => document.querySelector(link.hash))
function markSection() {
  const atEnd = window.scrollY + innerHeight >= root.scrollHeight - 2
  const index = atEnd ? links.length - 1 : sections.findLastIndex(el => el.getBoundingClientRect().top <= 100)
  links.forEach((link, i) => {
    if (i === Math.max(index, 0)) link.setAttribute('aria-current', 'location')
    else link.removeAttribute('aria-current')
  })
}
window.addEventListener('scroll', markSection, { passive: true })
window.addEventListener('resize', markSection)
modulesStage()
scenariosStage(motion)
roverStage(motion)
markSection()
