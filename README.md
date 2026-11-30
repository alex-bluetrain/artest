# artest

Visor AR del living (three.js + WebXR). Copia estática de `~/Projects/blender/living-room/web/` publicada en GitHub Pages:

**https://alex-bluetrain.github.io/artest/**

Abrir en Chrome Android y tocar la pantalla para entrar en AR. Arranca a 1.00 m de altura, mirando horizontal.

## Contenido

- `index.html`, `main.js`: el visor (mismos archivos que en `living-room/web/`).
- `living_room_pbr_etc1s.glb` (por defecto) y `living_room_pbr.glb` (`?tex=webp`): la escena `Web` de `living_room.blend`.
- `node_modules/three/`: solo los archivos de three.js que usa el visor.

Parámetros de URL (luces, cámara, estabilizador): ver `README.md` de `living-room`. Ejemplo: `?plafones=frente,atras&amb=0.2`.

## Actualizar

No editar acá: los cambios se hacen en `living-room`, se copian los 4 archivos de arriba y se pushea con la cuenta `alex-bluetrain`.
