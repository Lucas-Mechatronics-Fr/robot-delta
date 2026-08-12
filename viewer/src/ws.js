/**
 * Le lien avec Python. Une WebSocket, et de quoi survivre à sa perte.
 *
 * Le serveur est lancé à la main (`delta sim`) : le cas « je viens de
 * relancer le serveur, l'onglet est resté ouvert » est fréquent. Une
 * reconnexion automatique évite le rechargement manuel — et l'état
 * complet revient tout seul, puisque le serveur renvoie config +
 * workspace + trajectory à chaque connexion.
 */

export class Link {
  /**
   * @param {(msg:object) => void} onMessage
   * @param {(up:boolean) => void} onStatus
   */
  constructor(onMessage, onStatus) {
    this.onMessage = onMessage;
    this.onStatus = onStatus;
    this.socket = null;
    this.retry = null;
    this.connect();
  }

  connect() {
    const proto = location.protocol === 'https:' ? 'wss' : 'ws';
    const socket = new WebSocket(`${proto}://${location.host}/ws`);
    this.socket = socket;

    socket.addEventListener('open', () => this.onStatus(true));
    socket.addEventListener('message', (ev) => {
      let msg;
      try {
        msg = JSON.parse(ev.data);
      } catch (err) {
        console.error('message illisible', err, ev.data);
        return;
      }
      this.onMessage(msg);
    });
    socket.addEventListener('close', () => {
      this.onStatus(false);
      // 1,5 s : assez pour laisser uvicorn redémarrer, assez peu pour
      // qu'on n'ait pas le temps d'aller cliquer sur « recharger ».
      clearTimeout(this.retry);
      this.retry = setTimeout(() => this.connect(), 1500);
    });
    socket.addEventListener('error', () => socket.close());
  }

  send(msg) {
    if (this.socket && this.socket.readyState === WebSocket.OPEN) {
      this.socket.send(JSON.stringify(msg));
      return true;
    }
    return false;
  }
}

/** Regroupe les rafales de saisie : une frappe ne doit pas replanifier. */
export function debounce(fn, delay = 250) {
  let timer = null;
  return (...args) => {
    clearTimeout(timer);
    timer = setTimeout(() => fn(...args), delay);
  };
}
