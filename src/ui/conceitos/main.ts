import './conceitos.css';
import { demoAEstrela } from './demoAEstrela';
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
        raiz.textContent = `Não foi possível abrir este interativo: ${String(erro)}`;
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
