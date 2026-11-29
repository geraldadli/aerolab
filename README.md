# AeroLab

AeroLab is a browser-based aerodynamics lab for students and early aircraft design exploration. Change one variable, see what happens to the forces, and ask the Hybrid AI coach to explain the result.

[Open AeroLab](https://virtual-aerospace-lab-f22bb.web.app/) · [Hybrid AI coach](https://virtual-aerospace-lab-f22bb.web.app/#wing-coach)

Built for the Web (Chrome) track of [#BuildHybridAI 2026](https://firebasehybridaihackathon.devpost.com/).

## Run from a fresh clone

Install Node.js 20 or later. The browser app has no npm dependencies or build step.

```sh
git clone https://github.com/geraldadli/aerolab.git
cd aerolab
npm run data:fetch
npm start
```

Open [http://127.0.0.1:4173](http://127.0.0.1:4173). The data command verifies all 17 versioned airfoil data and source files against the size and SHA-256 in [the manifest](scripts/airfoil-data-manifest.json) before installing them in `dist/airfoil-data/v1/`. Run it again to verify the installed copy or replace missing files. Airfoil Lab and imported sections in Wing Fundamentals use this dataset.

Run `npm test` for the numerical, replay, and data-handling tests. Run `npm run data:restore-reports` to unpack the three large flight verification reports before using their analysis scripts. The replay data and test fixtures needed for normal use are included in the clone.

## Three ways to use AeroLab

- **Wing Fundamentals.** Choose **Try doubling speed**, then set airspeed from 20 to 40 m/s. Compare the calculated lift and drag and select **Explain these results** for a brief explanation.
- **Airfoil Lab.** Compare E387, SD7037, and Clark-Y at a common condition. Send SD7037 to Wing Fundamentals to recalculate the finite-wing estimate using its section data.
- **Aircraft Flight.** Replay calm air and a 0.10 m/s crosswind from either side. Scrub the 3D aircraft, inspect color-coded forces, and download the run. The **Design & weather lab** is a separate model for comparing trainer designs across environmental and payload conditions.

Use **AI coaches** in the workspace navigation to go directly to the Wing Fundamentals, Airfoil Lab, or Design & weather coach. The menu identifies which coaches use hybrid or cloud inference.

## Test Hybrid AI on the live site

1. Open [the Hybrid AI coach](https://virtual-aerospace-lab-f22bb.web.app/#wing-coach) in current desktop Chrome. If Chrome needs the local model, select **Prepare on-device** and wait for it to become ready.
2. Leave cloud fallback off and select **Explain these results**. A successful local answer is labelled **On-device AI**.
3. In a browser where the local model is unavailable, enable **Allow cloud fallback** and run the same explanation. A successful cloud answer is labelled **Cloud AI**. The coach displays first-text and completion times.

[The Firebase adapter](dist/firebase-client.js) imports Firebase AI Logic at runtime, prepares Chrome's on-device model, and streams the response. The Wing Fundamentals coach uses `ONLY_ON_DEVICE` with cloud consent off and `PREFER_ON_DEVICE` with consent on. Cloud access uses Firebase App Check. The wing solver supplies the numbers and the calculation stays visible while AI responds. Airfoil Lab and the Design & weather lab use explicitly selected cloud coaching.

The published site has passed on-device and public cloud fallback checks in Chrome. Firebase Hosting serves the app. Firebase Authentication and Firestore support optional notebook sync, with [rules](firestore.rules) that scope notebooks to their owners.

## Use your own Firebase project

The local simulations, replays, and notebook work after the data setup. For AI and cloud notebook testing, use your own Firebase web app configuration.

1. Register a Firebase web app and enable [Firebase AI Logic](https://firebase.google.com/docs/ai-logic/hybrid/web/get-started). Configure [App Check](https://firebase.google.com/docs/ai-logic/app-check) with a reCAPTCHA Enterprise key for your hosting domain. For local development, use the [App Check debug provider](https://firebase.google.com/docs/app-check/web/debug-provider) and register your development browser's token in your own project.
2. In the local Wing Fundamentals UI, open **AI & Notebook**. Enter your web configuration and site key, select the localhost debug option when appropriate, then choose **Connect Firebase**.
3. For notebook sync, enable anonymous sign-in and deploy the included Firestore rules to your project. For defaults across all labs, populate `dist/firebase-config.js` in a separate deployment copy with your own configuration. The committed file contains placeholders.

## Models and sources

AeroLab was built during the hackathon. Third-party components include the [Firebase JavaScript SDK](https://github.com/firebase/firebase-js-sdk), [AeroSandbox](https://github.com/peterdsharpe/AeroSandbox), [NeuralFoil](https://github.com/peterdsharpe/NeuralFoil), and the [UIUC airfoil data and wind-tunnel program](https://m-selig.ae.illinois.edu/pd.html). See the [NeuralFoil analysis notebook](https://www.kaggle.com/code/geraldadli/aerolab-neuralfoil-kaggle) and the [published data source manifest](https://virtual-aerospace-lab-f22bb.web.app/airfoil-data/v1/sources/manifest.json). The code is [MIT licensed](LICENSE). Third-party data retain their own terms and notices.

- [Aircraft Flight guide](docs/aircraft-flight.md) covers the controls, solver, and result limits.
- [Development story](docs/aircraft-flight-story.md) follows the work from the wing experiment to the 3D flight view.
- `simulation/` contains the trainer generation and engineering models. `dist/` contains the website. `tests/` contains the solver and data checks.

The wing and flight results are educational model predictions. The 3D trainer view replays calculated solver samples. Trainer-specific hardware validation of the propulsion, wake, and stall recovery remains open.
