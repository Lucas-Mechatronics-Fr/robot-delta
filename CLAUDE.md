## graphify

This project has a knowledge graph at graphify-out/ with god nodes, community structure, and cross-file relationships.

Rules:
- For codebase questions, first run `graphify query "<question>"` when graphify-out/graph.json exists. Use `graphify path "<A>" "<B>"` for relationships and `graphify explain "<concept>"` for focused concepts. These return a scoped subgraph, usually much smaller than GRAPH_REPORT.md or raw grep output.
- If graphify-out/wiki/index.md exists, use it for broad navigation instead of raw source browsing.
- Read graphify-out/GRAPH_REPORT.md only for broad architecture review or when query/path/explain do not surface enough context.
- After modifying code, run `graphify update .` to keep the graph current (AST-only, no API cost).

## Architecture logicielle

Le dossier `Documentations/architecture/` décrit l'architecture cible du logiciel PC (config, simulation, planification, pilotage). Ses documents partagent des chiffres et des hypothèses ; modifier une valeur à un seul endroit rend le dossier incohérent.

Règles :
- Avant de répondre à une question sur l'architecture, la simulation, la planification de trajectoire ou le protocole de communication, lire `Documentations/architecture/README.md`.
- **Dès qu'une décision est prise sur un point listé dans `Documentations/architecture/07-questions-ouvertes.md`** (rapport de réduction, accélération max, streaming/autonome, débit série, type de pince, arrêt d'urgence, découpage CAO, géométrie, fins de course, 4ᵉ axe, PC cible) :
  1. consigner la réponse dans `07-questions-ouvertes.md` ;
  2. ouvrir `09-tracabilite.md` et **propager dans chaque fichier listé sur la ligne de cette question**, sans en sauter un ;
  3. mettre à jour l'état de la question et le journal en bas de `09-tracabilite.md`.
- Cela vaut aussi quand la décision arrive de biais, au détour d'une autre discussion — c'est le cas le plus fréquent et le plus facile à manquer.
- Toute valeur chiffrée nouvelle ou modifiée dans ces documents doit être ajoutée au tableau « Valeurs partagées — où elles vivent » de `09-tracabilite.md`.
- Signaler explicitement à l'utilisateur si un document devient obsolète et ne peut pas être mis à jour dans la foulée. Un document qui ment est pire qu'un document absent.
