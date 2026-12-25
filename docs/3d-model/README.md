# HANGOR boat: 3D model

The hull, frame, electronics and thrusters of the boat, for the website, for prints and for
checking positions. Nothing in the software reads these files.

![Front corner](pictures/front-three-quarter.png)

| File | Use |
| --- | --- |
| `hangor-boat.glb` | Website and viewers: whole boat with colours and clear acrylic, metres, Y up |
| `hangor-boat.step` | CAD. **Not the whole boat**: leaves out the T200s, both cameras and the older printed parts (they are meshes) |
| `hangor-boat-stl.zip` | Whole boat as one STL, no colours |
| `pictures/` | Eight views, 2400 x 1600 |
| `print/` | STL files of the earlier printed parts, mm. The new fuse trays and stop-button saddle are in the STEP file only |

On a web page:

```html
<script type="module" src="https://cdn.jsdelivr.net/npm/@google/model-viewer@3.5.0/dist/model-viewer.min.js"></script>
<model-viewer src="hangor-boat.glb" alt="HANGOR autonomous boat" camera-controls auto-rotate
  shadow-intensity="1" style="width:100%;height:520px"></model-viewer>
```

## Sizes (GUESS: scaled from photos, errors of about 20 mm)

Do not copy these into `extrinsics.yaml` as measured. Q-006 and T-109 still need a tape measure.

| What | Model |
| --- | --- |
| Each hull | 1040 x 320 x 360 mm |
| Hull centre to hull centre | 560 mm |
| Deck | 840 x 466 mm (the real sheet is wider and would need trimming) |
| Thrusters, left to right / front to rear | 560 mm / 525 mm |

## Check on the real boat

- **Thrusters:** all four are at 45 deg with the pointed cone inward: the front pair inward and
  forward (seen in photos), the rear pair inward and backward (from the team's drawing, not seen
  in a photo). Spin each motor alone at low power to find its direction before setting
  `reversed` in `vehicle.yaml` (T-208).
- **Emergency stop, main fuse, contactor and thruster fuses are a proposal. They are not on the
  real boat yet.** Do not power the thrusters until they are fitted and someone qualified has
  checked the ratings, the wiring and whether the contactor needs pre-charge.
- The ring guards are open at both ends: fingers can reach the blades.
- The thruster mounts carry all the thrust and are not strength-tested. Use PETG or ASA, not PLA.
- With guessed weights (29 kg), the simulated boat floats about 3 deg nose-down.
