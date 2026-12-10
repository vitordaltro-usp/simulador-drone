import 'katex/dist/katex.min.css';
import renderMathInElement from 'katex/contrib/auto-render';
import './conceitos.css';
import { EN, t } from './util';
import { demoAEstrela } from './demoAEstrela';
import { demoLidar } from './demoLidar';
import { demoLogOdds } from './demoLogOdds';
import { demoPassoFixo } from './demoPassoFixo';
import { demoRastreador } from './demoRastreador';
import { demoRaycast } from './demoRaycast';
import { demoThree } from './demoThree';
import { demoIntegradores } from './demoIntegradores';
import { demoMixer } from './demoMixer';
import { demoPID } from './demoPID';
import { demoCascata, demoSemControle } from './demoPlanar';
import { demoQuaternio } from './demoQuaternio';
import { demoRRT } from './demoRRT';
import { demoSnap } from './demoSnap';

// Página de conceitos: texto em conceitos.html, interativos aqui.
// Cada interativo só é montado quando chega perto da tela, e só anima
// enquanto está visível (ver animarQuandoVisivel em util.ts).

// Equações em LaTeX no HTML: $$…$$ em bloco e \(…\) no meio do texto.
const principal = document.querySelector('main');
if (principal) {
  renderMathInElement(principal, {
    delimiters: [
      { left: '$$', right: '$$', display: true },
      { left: '\\(', right: '\\)', display: false },
    ],
    macros: { '\\sen': EN ? '\\sin' : '\\operatorname{sen}' },
    throwOnError: false,
  });
}

const DEMOS: Record<string, (raiz: HTMLElement) => void> = {
  quaternio: demoQuaternio,
  integradores: demoIntegradores,
  semControle: demoSemControle,
  mixer: demoMixer,
  pid: demoPID,
  cascata: demoCascata,
  aEstrela: demoAEstrela,
  rrt: demoRRT,
  snap: demoSnap,
  raycast: demoRaycast,
  lidar: demoLidar,
  logOdds: demoLogOdds,
  rastreador: demoRastreador,
  passoFixo: demoPassoFixo,
  three: demoThree,
};

const montar = new IntersectionObserver(
  (entradas) => {
    for (const e of entradas) {
      if (!e.isIntersecting) continue;
      const raiz = e.target as HTMLElement;
      montar.unobserve(raiz);
      const nome = raiz.dataset.demo ?? '';
      try {
        DEMOS[nome]?.(raiz);
      } catch (erro) {
        raiz.textContent = `${t('Não foi possível abrir este interativo', 'Could not open this interactive')}: ${String(erro)}`;
      }
    }
  },
  { rootMargin: '400px 0px' },
);
for (const raiz of document.querySelectorAll<HTMLElement>('[data-demo]')) montar.observe(raiz);

// Índice lateral: destaca a seção que está na tela.
const links = new Map<string, HTMLAnchorElement>();
for (const a of document.querySelectorAll<HTMLAnchorElement>('#indice a[href^="#"]'))
  links.set(a.hash.slice(1), a);
const secoes = [...document.querySelectorAll<HTMLElement>('main section[id]')];
const observadorSecoes = new IntersectionObserver(
  (entradas) => {
    for (const e of entradas) {
      if (!e.isIntersecting) continue;
      for (const a of links.values()) a.classList.remove('atual');
      links.get(e.target.id)?.classList.add('atual');
    }
  },
  { rootMargin: '-30% 0px -60% 0px' },
);
for (const s of secoes) observadorSecoes.observe(s);

// Troca de idioma: leva junto a seção em que o leitor está (#âncora).
for (const a of document.querySelectorAll<HTMLAnchorElement>('a.trocar-idioma')) {
  a.addEventListener('click', () => {
    a.hash = location.hash;
  });
}
