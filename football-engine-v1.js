/* WorldOS football engine; extracted from stage 07. Stable API v1. No network or DOM access. */
(function(){
      "use strict";
      const FRAMEWORK_VERSION = 3,
        UNITS = Object.freeze({
          unitsPerMetre: 10,
          metresPerUnit: 0.1,
          millimetresPerUnit: 100,
          secondsPerTimeUnit: 1,
        }),
        PHYSICS = Object.freeze({
          airDensityKgM3: 1.225,
          ballMassKg: 0.43,
          ballRadiusM: 0.11,
          ballAreaM2: Math.PI * 0.11 * 0.11,
          dragCoefficient: 0.23,
          rollingResistance: 0.055,
          groundRestitution: 0.55,
          groundTangentialRetention: 0.88,
          ballMomentKgM2: (2 / 3) * 0.43 * 0.11 * 0.11,
          footRadiusM: 0.105,
          footBallFriction: 0.52,
          footBallContactSeconds: 0.012,
          handRadiusM: 0.09,
          gripStiffnessNPerM: 4200,
          gripDampingNsPerM: 38,
          // Fast-forward compromise: line crossings are swept, while articulated
          // bodies use an 80 ms ceiling to keep high-speed training usable in-browser.
          maxStepSeconds: 0.08,
        }),
        // Adult-male mean segment mass fractions from de Leva (1996),
        // DOI 10.1016/0021-9290(95)00178-6. This is an explicit population
        // profile, not a universal human constant. The body core keeps the
        // profile replaceable so sex-, age-, and morphology-specific data can
        // be added without changing controllers or football rules.
        BODY_SEGMENT_MASS_PROFILE = Object.freeze({
          id: "de-leva-1996-adult-male-mean",
          source: "https://doi.org/10.1016/0021-9290(95)00178-6",
          segments: Object.freeze({
            head: 0.0694,
            trunk: 0.4346,
            leftUpperArm: 0.0271,
            rightUpperArm: 0.0271,
            leftForearm: 0.0162,
            rightForearm: 0.0162,
            leftHand: 0.0061,
            rightHand: 0.0061,
            leftThigh: 0.1416,
            rightThigh: 0.1416,
            leftShank: 0.0433,
            rightShank: 0.0433,
            leftFoot: 0.0137,
            rightFoot: 0.0137,
          }),
        }),
        // Segment-local COM positions and radii of gyration are the adjusted
        // adult-male means reported by de Leva (1996). Lengths are deliberately
        // kept in a separate, replaceable engineering profile assembled from
        // published stature proportions. They are estimates, not measured
        // dimensions of an individual player.
        BODY_SEGMENT_INERTIA_PROFILE = Object.freeze({
          id: "de-leva-1996-adult-male-inertia-with-stature-lengths",
          inertiaSource: "https://doi.org/10.1016/0021-9290(95)00178-6",
          lengthSource: "https://staging.drfop.org/items/show/179763",
          population: "college-aged Caucasian male mean",
          lengthModel: "stature-proportional engineering estimate",
          localFrame: Object.freeze({
            origin: "segment-center-of-mass",
            basis: "segment-principal-axes",
            directionality: "unsigned-principal-axes-not-a-signed-anatomical-frame",
            longitudinalAxis: "segment-longitudinal-unsigned",
            axisSemantics: Object.freeze({
              x: Object.freeze({ anatomicalAxis: "sagittal", lineOfAction: "anterior-posterior", rotationPlane: "frontal", inertiaComponent: "Ixx" }),
              y: Object.freeze({ anatomicalAxis: "longitudinal", lineOfAction: "proximal-distal", rotationPlane: "transverse", inertiaComponent: "Iyy" }),
              z: Object.freeze({ anatomicalAxis: "transverse", lineOfAction: "medial-lateral", rotationPlane: "sagittal", inertiaComponent: "Izz" }),
            }),
            handedness: "right-handed",
          }),
          types: Object.freeze({
            head: Object.freeze({ lengthFractionOfStature: 0.182, comFromProximal: 0.5002, gyration: Object.freeze({ x: 0.303, y: 0.315, z: 0.261 }) }),
            trunk: Object.freeze({ lengthFractionOfStature: 0.288, comFromProximal: 0.5138, gyration: Object.freeze({ x: 0.328, y: 0.306, z: 0.169 }) }),
            upperArm: Object.freeze({ lengthFractionOfStature: 0.189, comFromProximal: 0.5772, gyration: Object.freeze({ x: 0.285, y: 0.269, z: 0.158 }) }),
            forearm: Object.freeze({ lengthFractionOfStature: 0.145, comFromProximal: 0.4574, gyration: Object.freeze({ x: 0.276, y: 0.265, z: 0.121 }) }),
            hand: Object.freeze({ lengthFractionOfStature: 0.128, comFromProximal: 0.79, gyration: Object.freeze({ x: 0.628, y: 0.513, z: 0.401 }) }),
            thigh: Object.freeze({ lengthFractionOfStature: 0.245, comFromProximal: 0.4095, gyration: Object.freeze({ x: 0.329, y: 0.329, z: 0.149 }) }),
            shank: Object.freeze({ lengthFractionOfStature: 0.246, comFromProximal: 0.4395, gyration: Object.freeze({ x: 0.251, y: 0.246, z: 0.102 }) }),
            foot: Object.freeze({ lengthFractionOfStature: 0.152, comFromProximal: 0.4415, gyration: Object.freeze({ x: 0.257, y: 0.245, z: 0.124 }) }),
          }),
          topology: Object.freeze({
            head: Object.freeze({ type: "head", parent: "trunk", proximalJoint: "cervical", distalJoint: "vertex" }),
            trunk: Object.freeze({ type: "trunk", parent: null, proximalJoint: "shoulderCenter", distalJoint: "hipCenter" }),
            leftUpperArm: Object.freeze({ type: "upperArm", parent: "trunk", proximalJoint: "leftShoulder", distalJoint: "leftElbow" }),
            rightUpperArm: Object.freeze({ type: "upperArm", parent: "trunk", proximalJoint: "rightShoulder", distalJoint: "rightElbow" }),
            leftForearm: Object.freeze({ type: "forearm", parent: "leftUpperArm", proximalJoint: "leftElbow", distalJoint: "leftWrist" }),
            rightForearm: Object.freeze({ type: "forearm", parent: "rightUpperArm", proximalJoint: "rightElbow", distalJoint: "rightWrist" }),
            leftHand: Object.freeze({ type: "hand", parent: "leftForearm", proximalJoint: "leftWrist", distalJoint: "leftDactylion" }),
            rightHand: Object.freeze({ type: "hand", parent: "rightForearm", proximalJoint: "rightWrist", distalJoint: "rightDactylion" }),
            leftThigh: Object.freeze({ type: "thigh", parent: "trunk", proximalJoint: "leftHip", distalJoint: "leftKnee" }),
            rightThigh: Object.freeze({ type: "thigh", parent: "trunk", proximalJoint: "rightHip", distalJoint: "rightKnee" }),
            leftShank: Object.freeze({ type: "shank", parent: "leftThigh", proximalJoint: "leftKnee", distalJoint: "leftAnkle" }),
            rightShank: Object.freeze({ type: "shank", parent: "rightThigh", proximalJoint: "rightKnee", distalJoint: "rightAnkle" }),
            leftFoot: Object.freeze({ type: "foot", parent: "leftShank", proximalJoint: "leftAnkle", distalJoint: "leftToe" }),
            rightFoot: Object.freeze({ type: "foot", parent: "rightShank", proximalJoint: "rightAnkle", distalJoint: "rightToe" }),
          }),
        }),
        // Signed world/anatomical convention for the neutral reference assembly.
        // ISB recommendations define local frames from anatomical landmarks; this
        // profile follows their anterior/superior/right convention but remains an
        // engineering reference until player-specific landmarks are measured.
        BODY_NEUTRAL_ASSEMBLY_PROFILE = Object.freeze({
          id: "isb-aligned-neutral-reference-v2",
          lowerLimbSource: "https://pubmed.ncbi.nlm.nih.gov/11934426/",
          upperLimbSource: "https://doi.org/10.1016/j.jbiomech.2004.05.042",
          breadthSource: "https://standards.nasa.gov/sites/default/files/standards/NASA/C/2022-04-08-NASA-STD-3001-Vol-2-Rev-C-Final.pdf",
          worldFrame: Object.freeze({
            origin: "ground-mid-soles",
            xPositive: "anterior",
            yPositive: "superior",
            zPositive: "subject-right",
            handedness: "right-handed",
          }),
          anatomicalFrame: Object.freeze({
            origin: "segment-center-of-mass",
            basis: "ISB-aligned-whole-body-neutral-reference",
            xPositive: "anterior",
            yPositive: "superior-or-proximal",
            zPositive: "subject-right",
            handedness: "right-handed",
            compliance: "not-a-complete-segment-specific-ISB-JCS",
          }),
          // NASA's 2022 standard gives a 32.3--44.5 cm biacromial range and
          // 148.6--194.6 cm stature range. Their range midpoints give 0.224.
          shoulderBreadthFractionOfStature: 0.224,
          // NASA range midpoints: ankle height 6.45 cm / stature 171.6 cm.
          ankleHeightFractionOfStature: 0.038,
          // Internal hip-centre separation is not supplied by the current body
          // inputs. This replaceable estimate prevents left/right overlap while
          // remaining explicitly lower confidence than measured pelvis landmarks.
          hipJointCenterSeparationFractionOfStature: 0.11,
          hipJointCenterBasis: "engineering-fallback-used-only-without-pelvis-measurements",
        }),
        // MRI-derived Harrington et al. (2007) pelvis-only single-variable
        // regression. Inputs are externally measured ASIS width and AP pelvis
        // depth; height/mass are never substituted for missing measurements.
        BODY_HIP_JOINT_CENTER_PROFILE = Object.freeze({
          id: "harrington-2007-pelvis-only-single-variable",
          source: "https://doi.org/10.1016/j.jbiomech.2006.02.003",
          coordinateFrame: Object.freeze({
            origin: "mid-ASIS",
            xPositive: "anterior",
            yPositive: "superior",
            zPositive: "subject-right",
            handedness: "right-handed",
          }),
          inputUnits: "metres",
          inputDefinitions: Object.freeze({
            pelvisWidthM: "distance-between-left-and-right-ASIS",
            pelvisDepthM: "distance-between-mid-ASIS-and-mid-PSIS",
          }),
          validation: "MRI-regression-with-leave-one-out-cross-validation",
        }),
        RULEBOOK = Object.freeze({
          edition: "IFAB-2026-27",
          keeperControlSeconds: 8,
          keeperTimeSanction: "corner",
          wholeBallMustCrossLine: true,
        }),
        C = {
        W: 105 * UNITS.unitsPerMetre,
        H: 68 * UNITS.unitsPerMetre,
        goalW: 73.2,
        goalH: 24.4,
        penX: 165,
        penHalf: 201.5,
        // Physical body width is about 44 cm (4.4 simulation units).
        playerBodyR: 2.2,
        // The top-down marker stays larger so shirt colour and number remain legible.
        playerDisplayR: 7,
        // Pitch geometry uses 10 simulation units per metre. A regulation
        // football is about 22 cm across, so its physical radius is 1.1 units.
        ballR: 1.1,
        // Kept larger than the collision body so the ball remains readable.
        ballDisplayR: 3.2,
        gravity: 9.81 * UNITS.unitsPerMetre,
        half: 45 * 60,
        match: 90 * 60,
      };
      const clamp = (v, a, b) => Math.max(a, Math.min(b, v)),
        d = (a, b) => Math.hypot(a.x - b.x, a.y - b.y),
        norm = (a) => Math.atan2(Math.sin(a), Math.cos(a));
      const ball = {
        x: 525,
        y: 340,
        z: 0,
        vx: 0,
        vy: 0,
        vz: 0,
        spinX: 0,
        spinZ: 0,
        previousPosition: { x: 525, y: 340, z: 0 },
        lastTeam: 1,
        lastPlayer: null,
        lastMethod: "none",
        deliberate: false,
        contacts: [],
        contactEvents: [],
        lastContactAt: -99,
        decisionPlayer: null,
        decisionTeam: null,
        decisionIntent: null,
        decisionContext: null,
        decisionExpectedDelta: 0,
        decisionStartValue: 0,
        decisionX: 0,
      };
      const G = {
        run: false,
        pause: false,
        speed: 1,
        time: C.match,
        period: 1,
        periodElapsed: 0,
        lostTime: 0,
        addedTimeTarget: null,
        addedTimeAnnounced: false,
        senseTime: 0,
        score: [0, 0],
        teams: [[], []],
        selected: null,
        last: 0,
        state: "kickoff",
        delay: 0,
        msg: "キックオフ待ち",
        offside: null,
        restartTaker: null,
        nextKickoff: null,
        celebration: null,
        matchRecorded: false,
        matchStats: null,
      };
      function normalizedQuaternion(quaternion) {
        const { w, x, y, z } = quaternion || {},
          magnitude = Math.hypot(w, x, y, z);
        if (![w, x, y, z].every(Number.isFinite) || !(magnitude > 0))
          throw new RangeError("rigid transform requires a finite nonzero quaternion");
        return { w: w / magnitude, x: x / magnitude, y: y / magnitude, z: z / magnitude };
      }
      function rotateVectorByQuaternion(quaternion, vector) {
        const q = normalizedQuaternion(quaternion),
          { x, y, z } = vector || {};
        if (![x, y, z].every(Number.isFinite))
          throw new RangeError("rigid transform requires a finite vector");
        const tx = 2 * (q.y * z - q.z * y),
          ty = 2 * (q.z * x - q.x * z),
          tz = 2 * (q.x * y - q.y * x);
        return {
          x: x + q.w * tx + (q.y * tz - q.z * ty),
          y: y + q.w * ty + (q.z * tx - q.x * tz),
          z: z + q.w * tz + (q.x * ty - q.y * tx),
        };
      }
      function transformPoint(transform, point) {
        const translation = transform?.translationM,
          rotated = rotateVectorByQuaternion(transform?.rotationQuaternion, point);
        if (![translation?.x, translation?.y, translation?.z].every(Number.isFinite))
          throw new RangeError("rigid transform requires a finite translation");
        return {
          x: rotated.x + translation.x,
          y: rotated.y + translation.y,
          z: rotated.z + translation.z,
        };
      }
      function composeRigidTransforms(worldFromParent, parentFromSegment) {
        const a = normalizedQuaternion(worldFromParent?.rotationQuaternion),
          b = normalizedQuaternion(parentFromSegment?.rotationQuaternion),
          translated = transformPoint(worldFromParent, parentFromSegment?.translationM),
          rotationQuaternion = normalizedQuaternion({
            w: a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
            x: a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
            y: a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
            z: a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w,
          });
        return { translationM: translated, rotationQuaternion };
      }
      function interpolatePoint(a, b, fraction) {
        return {
          x: a.x + (b.x - a.x) * fraction,
          y: a.y + (b.y - a.y) * fraction,
          z: a.z + (b.z - a.z) * fraction,
        };
      }
      function createAssembledRigidState(centerOfMassWorldM) {
        return {
          assemblyStatus: "assembled-neutral-reference",
          worldFromSegment: {
            translationM: { ...centerOfMassWorldM },
            rotationQuaternion: { w: 1, x: 0, y: 0, z: 0 },
          },
          linearVelocityMPerSec: { x: 0, y: 0, z: 0 },
          angularVelocityRadPerSec: { x: 0, y: 0, z: 0 },
        };
      }
      function predictHipJointCentersFromPelvis({ pelvisWidthM, pelvisDepthM } = {}) {
        if (![pelvisWidthM, pelvisDepthM].every(value => Number.isFinite(value) && value > 0))
          throw new RangeError("Harrington HJC prediction requires positive finite pelvis width and depth in metres");
        const posteriorM = 0.24 * pelvisDepthM + 0.0099,
          inferiorM = 0.30 * pelvisWidthM + 0.0109,
          lateralM = 0.33 * pelvisWidthM + 0.0073;
        return {
          method: BODY_HIP_JOINT_CENTER_PROFILE.id,
          fromMidAsisM: {
            left: { x: -posteriorM, y: -inferiorM, z: -lateralM },
            right: { x: -posteriorM, y: -inferiorM, z: lateralM },
          },
          posteriorM,
          inferiorM,
          lateralM,
          separationM: 2 * lateralM,
        };
      }
      function createNeutralLandmarks(heightM, lengths, pelvisMeasurements) {
        const shoulderHalfM = heightM * BODY_NEUTRAL_ASSEMBLY_PROFILE.shoulderBreadthFractionOfStature / 2,
          ankleY = heightM * BODY_NEUTRAL_ASSEMBLY_PROFILE.ankleHeightFractionOfStature,
          hipY = ankleY + lengths.shank + lengths.thigh,
          shoulderY = hipY + lengths.trunk,
          hasAnyPelvisMeasurement = pelvisMeasurements != null &&
            (pelvisMeasurements.pelvisWidthM != null || pelvisMeasurements.pelvisDepthM != null),
          measuredPelvis = hasAnyPelvisMeasurement
            ? predictHipJointCentersFromPelvis(pelvisMeasurements)
            : null,
          hipHalfM = measuredPelvis?.lateralM ??
            heightM * BODY_NEUTRAL_ASSEMBLY_PROFILE.hipJointCenterSeparationFractionOfStature / 2,
          side = (name) => name === "right" ? 1 : -1,
          points = {
            hipCenter: { x: 0, y: hipY, z: 0 },
            shoulderCenter: { x: 0, y: shoulderY, z: 0 },
            cervical: { x: 0, y: shoulderY, z: 0 },
            vertex: { x: 0, y: shoulderY + lengths.head, z: 0 },
          };
        if (measuredPelvis) {
          if (!(pelvisMeasurements.pelvisWidthM < heightM && pelvisMeasurements.pelvisDepthM < heightM))
            throw new RangeError("pelvis measurements must be smaller than body height");
          const midAsis = {
            x: measuredPelvis.posteriorM,
            y: hipY + measuredPelvis.inferiorM,
            z: 0,
          };
          points.midASIS = midAsis;
          points.leftASIS = { ...midAsis, z: -pelvisMeasurements.pelvisWidthM / 2 };
          points.rightASIS = { ...midAsis, z: pelvisMeasurements.pelvisWidthM / 2 };
          points.midPSIS = { ...midAsis, x: midAsis.x - pelvisMeasurements.pelvisDepthM };
        }
        for (const name of ["left", "right"]) {
          const zShoulder = side(name) * shoulderHalfM,
            zHip = side(name) * hipHalfM;
          points[`${name}Shoulder`] = { x: 0, y: shoulderY, z: zShoulder };
          points[`${name}Elbow`] = { x: 0, y: shoulderY - lengths.upperArm, z: zShoulder };
          points[`${name}Wrist`] = { x: 0, y: shoulderY - lengths.upperArm - lengths.forearm, z: zShoulder };
          points[`${name}Dactylion`] = { x: 0, y: shoulderY - lengths.upperArm - lengths.forearm - lengths.hand, z: zShoulder };
          points[`${name}Hip`] = { x: 0, y: hipY, z: zHip };
          points[`${name}Knee`] = { x: 0, y: ankleY + lengths.shank, z: zHip };
          points[`${name}Ankle`] = { x: 0, y: ankleY, z: zHip };
          points[`${name}Toe`] = { x: lengths.foot, y: ankleY, z: zHip };
          points[`${name}SoleContactReference`] = { x: lengths.foot / 2, y: 0, z: zHip };
        }
        return {
          points,
          pelvis: measuredPelvis ? {
            measurementStatus: "measured-scalar-input",
            pelvisWidthM: pelvisMeasurements.pelvisWidthM,
            pelvisDepthM: pelvisMeasurements.pelvisDepthM,
            hipJointCenterMethod: measuredPelvis.method,
            hipJointCenterOffsetsFromMidAsisM: measuredPelvis.fromMidAsisM,
            hipJointCenterSeparationM: measuredPelvis.separationM,
            coordinateFrameStatus: "neutral-aligned-landmark-reference-not-a-measured-3d-ISB-frame",
          } : {
            measurementStatus: "unavailable",
            pelvisWidthM: null,
            pelvisDepthM: null,
            hipJointCenterMethod: BODY_NEUTRAL_ASSEMBLY_PROFILE.hipJointCenterBasis,
            hipJointCenterOffsetsFromMidAsisM: null,
            hipJointCenterSeparationM: 2 * hipHalfM,
            coordinateFrameStatus: "unavailable-without-pelvis-landmarks",
          },
        };
      }
      function createPhysicalBody(heightCm, massKg, pelvisMeasurements = null) {
        if (!(heightCm > 0) || !(massKg > 0))
          throw new RangeError("physical body requires positive height and mass");
        const heightM = heightCm / 100,
          typeLengthsM = Object.fromEntries(
            Object.entries(BODY_SEGMENT_INERTIA_PROFILE.types).map(
              ([type, parameters]) => [type, heightM * parameters.lengthFractionOfStature],
            ),
          ),
          neutralReference = createNeutralLandmarks(heightM, typeLengthsM, pelvisMeasurements),
          neutralLandmarksM = neutralReference.points;
        const segments = Object.entries(BODY_SEGMENT_MASS_PROFILE.segments).map(
          ([id, massFraction]) => {
            const link = BODY_SEGMENT_INERTIA_PROFILE.topology[id],
              parameters = BODY_SEGMENT_INERTIA_PROFILE.types[link.type],
              segmentMassKg = massKg * massFraction,
              lengthM = heightM * parameters.lengthFractionOfStature,
              inertiaComponent = (radiusFraction) =>
                segmentMassKg * (lengthM * radiusFraction) ** 2;
            return {
              id,
              type: link.type,
              parentSegmentId: link.parent,
              proximalJoint: link.proximalJoint,
              distalJoint: link.distalJoint,
              massFraction,
              massKg: segmentMassKg,
              lengthFractionOfStature: parameters.lengthFractionOfStature,
              lengthM,
              centerOfMassFromProximalFraction: parameters.comFromProximal,
              centerOfMassFromProximalM: lengthM * parameters.comFromProximal,
              localFrame: { ...BODY_SEGMENT_INERTIA_PROFILE.localFrame },
              anatomicalFrame: { ...BODY_NEUTRAL_ASSEMBLY_PROFILE.anatomicalFrame },
              inertiaTensorAtComKgM2: {
                xx: inertiaComponent(parameters.gyration.x),
                yy: inertiaComponent(parameters.gyration.y),
                zz: inertiaComponent(parameters.gyration.z),
                xy: 0,
                xz: 0,
                yz: 0,
              },
              neutralGeometry: {
                proximalLandmarkWorldM: { ...neutralLandmarksM[link.proximalJoint] },
                distalLandmarkWorldM: { ...neutralLandmarksM[link.distalJoint] },
              },
              rigidState: createAssembledRigidState(
                interpolatePoint(
                  neutralLandmarksM[link.proximalJoint],
                  neutralLandmarksM[link.distalJoint],
                  parameters.comFromProximal,
                ),
              ),
            };
          },
        ),
          centerOfMassWorldM = segments.reduce(
            (sum, segment) => {
              const point = segment.rigidState.worldFromSegment.translationM;
              sum.x += point.x * segment.massKg / massKg;
              sum.y += point.y * segment.massKg / massKg;
              sum.z += point.z * segment.massKg / massKg;
              return sum;
            },
            { x: 0, y: 0, z: 0 },
          );
        return {
          schema: "human-physical-body-v5",
          populationProfile: BODY_SEGMENT_MASS_PROFILE.id,
          inertiaProfile: BODY_SEGMENT_INERTIA_PROFILE.id,
          heightM,
          massKg,
          segments,
          centerOfMassWorldM,
          neutralAssembly: {
            profile: BODY_NEUTRAL_ASSEMBLY_PROFILE.id,
            worldFrame: { ...BODY_NEUTRAL_ASSEMBLY_PROFILE.worldFrame },
            shoulderBreadthM: heightM * BODY_NEUTRAL_ASSEMBLY_PROFILE.shoulderBreadthFractionOfStature,
            hipJointCenterSeparationM: neutralReference.pelvis.hipJointCenterSeparationM,
            ankleHeightM: heightM * BODY_NEUTRAL_ASSEMBLY_PROFILE.ankleHeightFractionOfStature,
            statureCoverageFraction: (typeLengthsM.shank + typeLengthsM.thigh + typeLengthsM.trunk + typeLengthsM.head) / heightM,
            pelvis: neutralReference.pelvis,
            landmarksM: neutralLandmarksM,
          },
          // Only low-level physical quantities belong here. No gait, target,
          // pose-success, football, sensory, or learning command is stored.
          lowLevelInput: {
            externalForcesN: [],
            jointTorquesNm: {},
          },
        };
      }
      function attackDirection(team, period = G.period) {
        const firstHalf = team === 0 ? 1 : -1;
        return period === 2 ? -firstHalf : firstHalf;
      }
      function defendsLeft(team) {
        return attackDirection(team) > 0;
      }
      function playerGameRecord(raw) {
        const p = {};
        for (const [key, value] of Object.entries(raw)) {
          const stored = "player_game_" + key;
          p[stored] = value;
          Object.defineProperty(p, key, {
            enumerable: false,
            get() {
              return p[stored];
            },
            set(v) {
              p[stored] = v;
            },
          });
        }
        return p;
      }
      function limb(side, abilities, condition) {
        return {
          side,
          // Structure and force capacity belong to the body. Motor technique does not.
          motorCalibration: rating01(abilities.motorCalibration, side + ".motorCalibration"),
          muscleQuality: rating01(abilities.muscleQuality, side + ".muscleQuality"),
          fatigue: condition01(condition.fatigue, side + ".fatigue"),
          load: 0,
          armMuscleQuality: rating01(abilities.armMuscleQuality, side + ".armMuscleQuality"),
          armFatigue: condition01(condition.armFatigue, side + ".armFatigue"),
          armLoad: 0,
          hip: 0,
          knee: 0.12,
          ankle: 0,
          shoulder: 0,
          elbow: 0.18,
          wrist: 0,
          fingers: 0,
          planted: false,
          hipPos: { x: 0, y: 0, z: 0 },
          kneePos: { x: 0, y: 0, z: 0 },
          anklePos: { x: 0, y: 0, z: 0 },
          foot: { x: 0, y: 0, z: 0 },
          previousFoot: { x: 0, y: 0, z: 0 },
          footVelocity: { x: 0, y: 0, z: 0 },
          lastBallContactAt: -99,
          shoulderPos: { x: 0, y: 0, z: 0 },
          elbowPos: { x: 0, y: 0, z: 0 },
          wristPos: { x: 0, y: 0, z: 0 },
          hand: { x: 0, y: 0, z: 0 },
          previousHand: { x: 0, y: 0, z: 0 },
        };
      }
      const INTENT_NAMES = ["pass", "shoot", "clear", "other"],
        BEHAVIOR_NAMES = [
          "carry",
          "press",
          "intercept",
          "mark",
          "cover",
          "support",
          "runBeyond",
          "width",
          "space",
        ],
        MEMORY_ACTIONS = [...INTENT_NAMES, ...BEHAVIOR_NAMES],
        GAZE_STRATEGIES = ["ball", "teammate", "threat", "space"],
        INTENT_FEATURES = 8,
        defaultIntentWeights = () =>
          Object.fromEntries(
            INTENT_NAMES.map((name) => [name, Array(INTENT_FEATURES).fill(0)]),
          );
      const defaultPolicy = () => ({
        kickRate: 0.85,
        scanFactor: 1,
        carryBias: 0.5,
        carryDirectness: 0.5,
        evadeBias: 0.5,
        shieldBias: 0.5,
        pressureRelease: 0.5,
        pressBias: 0.5,
        interceptBias: 0.5,
        coverBias: 0.5,
        markBias: 0.5,
        spaceBias: 0.5,
        supportBias: 0.5,
        runBeyondBias: 0.5,
        widthBias: 0.5,
        offsideCaution: 0.5,
        kickForwardBias: 0.5,
        kickDistanceBias: 0.5,
        kickHeightBias: 0.5,
        passIntent: 0.5,
        shootIntent: 0.5,
        clearIntent: 0.5,
        otherIntent: 0.5,
        riskBias: 0.5,
        aerialBias: 0.5,
        energyBias: 0.5,
        reward: 0,
        matchReward: 0,
        predictionErrorTotal: 0,
        player_game_intent_weights: defaultIntentWeights(),
        player_game_episodic_memory: [],
        player_game_gaze_policy: {
          ball: 0.5,
          teammate: 0.5,
          threat: 0.5,
          space: 0.5,
        },
        games: 0,
      });
      // Season-mode boundary. All player-specific inputs belong to the world.
      const SEASON_MATCH_SCHEMA = "worldos-football-match-input/v1";
      const SEASON_RESULT_SCHEMA = "worldos-football-match-result/v1";
      const BODY_ABILITY_KEYS = ["lowerMuscle", "upperMuscle", "coreStrength", "flexibility", "neuromuscular", "aerobic", "anaerobic", "recovery"];
      const MIND_ABILITY_KEYS = ["reaction", "anticipation", "spatial", "composure", "attention", "risk", "learningRate"];
      const SENSE_ABILITY_KEYS = ["scan", "accuracy"];
      let seasonMatch = null, seasonResult = null;
      function copySeasonData(value) {
        // JSON-only boundary, no references to world-owned objects.
        return JSON.parse(JSON.stringify(value, (key, v) => {
          if (v === undefined || typeof v === "function" || typeof v === "symbol" || typeof v === "bigint" || (typeof v === "number" && !Number.isFinite(v)))
            throw new TypeError("Non-JSON season data: " + key);
          return v;
        }));
      }
      function requireRecord(v, path) {
        if (!v || typeof v !== "object" || Array.isArray(v)) throw new TypeError(path + " must be an object");
        return v;
      }
      function requireId(v, path) {
        if (typeof v !== "string" || !v.trim()) throw new TypeError(path + " must be a non-empty string");
        return v;
      }
      function requireNumber(v, min, max, path) {
        if (!Number.isFinite(v) || v < min || v > max) throw new RangeError(path + " out of range");
        return v;
      }
      function positiveNumber(v, path) {
        if (!Number.isFinite(v) || v <= 0) throw new RangeError(path + " must be positive");
        return v;
      }
      function rating01(v, path) { return requireNumber(v, 1, 100, path) / 100; }
      function condition01(v, path) { return requireNumber(v, 0, 100, path) / 100; }
      function condition100(v) { return clamp(v, 0, 1) * 100; }
      function validateExperience(experience, path) {
        if (experience === null) return defaultPolicy(); // Explicitly new player, not a missing value.
        const p = copySeasonData(requireRecord(experience, path));
        const defaults = defaultPolicy();
        for (const key of Object.keys(defaults)) {
          if (!Object.hasOwn(p, key)) throw new TypeError(path + "." + key + " missing");
          if (typeof defaults[key] === "number") {
            if (key === "games") {
              if (!Number.isSafeInteger(p[key]) || p[key] < 0) throw new RangeError(path + ".games invalid");
            } else if (key === "kickRate") requireNumber(p[key], 0.3, 1.4, path + "." + key);
            else if (key === "scanFactor") requireNumber(p[key], 0.7, 1.35, path + "." + key);
            else if (["reward", "matchReward", "predictionErrorTotal"].includes(key)) {
              if (!Number.isFinite(p[key])) throw new RangeError(path + "." + key + " invalid");
            } else requireNumber(p[key], 0, 1, path + "." + key);
          }
        }
        const w = requireRecord(p.player_game_intent_weights, path + ".intentWeights");
        for (const key of INTENT_NAMES) {
          if (!Array.isArray(w[key]) || w[key].length !== INTENT_FEATURES) throw new TypeError(path + ".intentWeights." + key);
          w[key].forEach(v => requireNumber(v, -0.8, 0.8, path + ".intentWeights." + key));
        }
        const gaze = requireRecord(p.player_game_gaze_policy, path + ".gazePolicy");
        for (const key of GAZE_STRATEGIES) requireNumber(gaze[key], 0.15, 0.85, path + ".gazePolicy." + key);
        if (!Array.isArray(p.player_game_episodic_memory) || p.player_game_episodic_memory.length > 144) throw new TypeError(path + ".episodicMemory invalid");
        for (const e of p.player_game_episodic_memory) {
          requireRecord(e, path + ".episode");
          if (!MEMORY_ACTIONS.includes(e.intent) || !Array.isArray(e.context) || e.context.length !== INTENT_FEATURES || !e.context.every(Number.isFinite) || !Number.isFinite(e.value)) throw new TypeError(path + ".episode invalid");
        }
        return p;
      }
      function validateSeasonPlayer(raw, path) {
        const p = copySeasonData(requireRecord(raw, path));
        requireId(p.playerId, path + ".playerId");
        if (p.playerId === "ball") throw new Error(path + ".playerId is reserved");
        requireId(p.revision, path + ".revision");
        if (!Number.isSafeInteger(p.shirtNumber) || p.shirtNumber < 1 || p.shirtNumber > 99) throw new RangeError(path + ".shirtNumber");
        if (!["left", "right"].includes(p.dominantFoot)) throw new TypeError(path + ".dominantFoot");
        const b = requireRecord(p.physical, path + ".physical");
        for (const key of ["heightCm", "massKg", "legLengthM", "maxHorizontalForceN", "maxBrakingForceN", "maxSpeedMps", "jumpLaunchSpeedMps", "visualLatencySec", "motorLatencySec", "coreFovDeg", "detailRangeM", "memorySpanSec"])
          positiveNumber(b[key], path + ".physical." + key);
        if (b.legLengthM >= b.heightCm / 100 || b.coreFovDeg > 360) throw new RangeError(path + ".physical geometry invalid");
        if (b.pelvisMeasurements != null) {
          requireRecord(b.pelvisMeasurements, path + ".physical.pelvisMeasurements");
          for (const key of ["pelvisWidthM", "pelvisDepthM"]) {
            positiveNumber(b.pelvisMeasurements[key], path + ".physical." + key);
            if (b.pelvisMeasurements[key] >= b.heightCm / 100) throw new RangeError(path + ".physical." + key);
          }
        }
        const a = requireRecord(p.abilities, path + ".abilities"), c = requireRecord(p.condition, path + ".condition");
        for (const key of [...BODY_ABILITY_KEYS, ...MIND_ABILITY_KEYS, ...SENSE_ABILITY_KEYS]) rating01(a[key], path + ".abilities." + key);
        for (const key of ["stamina", "stress", "fatigue", "lactateIndex"]) condition01(c[key], path + ".condition." + key);
        for (const side of ["left", "right"]) {
          const limbAbilities = requireRecord(a[side], path + ".abilities." + side), limbCondition = requireRecord(c[side], path + ".condition." + side);
          for (const key of ["motorCalibration", "muscleQuality", "armMuscleQuality"]) rating01(limbAbilities[key], path + ".abilities." + side + "." + key);
          for (const key of ["fatigue", "armFatigue"]) condition01(limbCondition[key], path + ".condition." + side + "." + key);
        }
        validateExperience(p.experience, path + ".experience");
        return p;
      }
      function prepareSeasonMatch(input) {
        if (seasonMatch && !seasonResult) throw new Error("Current match not finished; reload intentionally to discard it");
        const data = copySeasonData(requireRecord(input, "match"));
        if (data.schema !== SEASON_MATCH_SCHEMA) throw new TypeError("Unsupported match input schema");
        requireId(data.matchId, "match.matchId");
        if (seasonMatch?.matchId === data.matchId) throw new Error("Match already prepared/finished in this instance");
        if (!Array.isArray(data.teams) || data.teams.length !== 2) throw new TypeError("Exactly two teams required");
        const ids = new Set(), teamIds = new Set();
        const prepared = data.teams.map((t, team) => {
          requireRecord(t, "team"); requireId(t.teamId, "team.teamId");
          if (teamIds.has(t.teamId)) throw new Error("Duplicate team ID");
          teamIds.add(t.teamId);
          if (!Array.isArray(t.players) || t.players.length !== F.length) throw new RangeError("Exactly 11 starters required per team");
          const numbers = new Set();
          return t.players.map((raw, slot) => {
            const p = validateSeasonPlayer(raw, "teams[" + team + "].players[" + slot + "]");
            if (ids.has(p.playerId)) throw new Error("Duplicate player ID: " + p.playerId);
            if (numbers.has(p.shirtNumber)) throw new Error("Duplicate shirt number within team");
            ids.add(p.playerId); numbers.add(p.shirtNumber);
            return player(team, slot, F[slot], p, t.teamId);
          });
        });
        // Commit only after both lineups and all inputs are validated.
        seasonMatch = data; seasonResult = null;
        Object.assign(G, { run: false, pause: false, time: C.match, period: 1, periodElapsed: 0, lostTime: 0, addedTimeTarget: null, addedTimeAnnounced: false, senseTime: 0, score: [0, 0], teams: prepared, selected: null, last: 0, state: "kickoff", delay: 0, offside: null, restartTaker: null, nextKickoff: null, celebration: null, matchRecorded: false, matchStats: { events: [], timeline: [], nextCapture: 0 } });
        Object.assign(ball, { contacts: [], contactEvents: [], lastContactAt: -99, decisionX: 0 });
        delete ball.lastContactOffsetMm; delete ball.lastContactImpulseNs;
        G1Audit.clear();
        kickoff(0);
        return { schema: SEASON_MATCH_SCHEMA, matchId: data.matchId, status: "prepared", players: prepared.flat().length };
      }
      function seasonPlayerSnapshot(p) {
        const before = p.seasonInput, after = copySeasonData(before), b = p.physiology;
        // Read current baseline parameters, never temporary effective running speed etc.
        // No body-mass, injury or long-term growth model is installed at this stage.
        const keepIfUnchanged = (old, current, initial, converted) => current === initial ? old : converted;
        for (const key of ["heightCm", "massKg", "maxHorizontalForceN", "maxBrakingForceN", "maxSpeedMps", "jumpLaunchSpeedMps"]) after.physical[key] = b[key];
        after.physical.legLengthM = b.legLength;
        for (const key of ["visualLatencySec", "motorLatencySec"]) after.physical[key] = p.cognition[key];
        after.physical.coreFovDeg = keepIfUnchanged(before.physical.coreFovDeg, p.fov, before.physical.coreFovDeg * Math.PI / 180, p.fov * 180 / Math.PI);
        after.physical.detailRangeM = keepIfUnchanged(before.physical.detailRangeM, p.range, before.physical.detailRangeM * UNITS.unitsPerMetre, p.range / UNITS.unitsPerMetre);
        after.physical.memorySpanSec = p.memorySpan;
        const exportRating = (old, current) => keepIfUnchanged(old, current, old / 100, requireNumber(current * 100, 1, 100, "output baseline rating"));
        for (const key of BODY_ABILITY_KEYS) after.abilities[key] = exportRating(before.abilities[key], b[key]);
        for (const key of MIND_ABILITY_KEYS) after.abilities[key] = exportRating(before.abilities[key], p.cognition[key]);
        for (const key of SENSE_ABILITY_KEYS) after.abilities[key] = exportRating(before.abilities[key], p[key]);
        for (const side of ["left", "right"]) for (const key of ["motorCalibration", "muscleQuality", "armMuscleQuality"]) after.abilities[side][key] = exportRating(before.abilities[side][key], p.limbs[side][key]);
        Object.assign(after.condition, { stamina: clamp(p.stamina, 0, 100), fatigue: condition100(b.fatigue), stress: condition100(b.stress), lactateIndex: condition100(b.lactate) });
        for (const side of ["left", "right"]) Object.assign(after.condition[side], { fatigue: condition100(p.limbs[side].fatigue), armFatigue: condition100(p.limbs[side].armFatigue) });
        after.experience = copySeasonData(p.learning);
        validateSeasonPlayer(after, "result." + p.id);
        return { playerId: p.id, teamId: p.teamId, inputRevision: before.revision, before: copySeasonData(before), after, matchStats: copySeasonData(p.match) };
      }
      function getSeasonMatchResult() {
        return seasonResult ? copySeasonData(seasonResult) : null;
      }
      function player(team, i, f, input, teamId) {
        const id = input.playerId, dominant = input.dominantFoot,
          physical = input.physical, abilities = input.abilities, condition = input.condition,
          learned = validateExperience(input.experience, id + ".experience"),
          physiology = {
            heightCm: physical.heightCm,
            massKg: physical.massKg,
            legLength: physical.legLengthM,
            ...Object.fromEntries(BODY_ABILITY_KEYS.map(key => [key, rating01(abilities[key], key)])),
            stress: condition01(condition.stress, "stress"),
            fatigue: condition01(condition.fatigue, "fatigue"),
            lactate: condition01(condition.lactateIndex, "lactateIndex"),
            maxHorizontalForceN: physical.maxHorizontalForceN,
            maxBrakingForceN: physical.maxBrakingForceN,
            maxSpeedMps: physical.maxSpeedMps,
            jumpLaunchSpeedMps: physical.jumpLaunchSpeedMps,
          },
          physicalBody = createPhysicalBody(physical.heightCm, physical.massKg, physical.pelvisMeasurements ?? null),
          cognition = {
            ...Object.fromEntries(MIND_ABILITY_KEYS.map(key => [key, rating01(abilities[key], key)])),
            visualLatencySec: physical.visualLatencySec,
            motorLatencySec: physical.motorLatencySec,
          };
        return playerGameRecord({
          id,
          team,
          no: input.shirtNumber,
          lineupSlot: i,
          teamId,
          seasonInput: copySeasonData(input),
          role: f[2],
          x: (team ? 1 - f[0] : f[0]) * C.W,
          y: f[1] * C.H,
          vx: 0,
          vy: 0,
          ax: 0,
          ay: 0,
          z: 0,
          vz: 0,
          jumpCool: 0,
          body: team ? Math.PI : 0,
          neck: 0,
          eyeYaw: 0,
          eyeTarget: 0,
          neckDir: 1,
          gazeStrategy: "space",
          gazeAngle: team ? Math.PI : 0,
          gazeHold: 0,
          gazeEpisode: null,
          sectorSeen: Array(8).fill(-99),
          stamina: condition.stamina,
          fov: physical.coreFovDeg * Math.PI / 180,
          range: physical.detailRangeM * UNITS.unitsPerMetre,
          scan: rating01(abilities.scan, "scan"),
          accuracy: rating01(abilities.accuracy, "accuracy"),
          memorySpan: physical.memorySpanSec,
          memory: new Map(),
          sensoryQueue: [],
          proprioception: null,
          contactSense: [],
          ballContactHistory: [],
          controlBelief: {
            probability: 0,
            confidence: 0,
            mode: "unknown",
            estimatedNextContactSec: null,
            causalCredit: 0,
            updatedAt: 0,
          },
          visionStats: { detail: 0, team: 0, fringe: 0, blocked: 0 },
          think: Math.random() * 0.2,
          target: null,
          intent: "shape",
          kickIntent: "none",
          cool: 0,
          hold: 0,
          protected: false,
          gkGrip: null,
          keeperReachTarget: null,
          restartExempt: null,
          dominant,
          limbs: {
            left: limb("left", abilities.left, condition.left),
            right: limb("right", abilities.right, condition.right),
          },
          stride: 0,
          strideRate: 0,
          balance: 1,
          ballFoot: dominant,
          supportFoot: dominant === "left" ? "right" : "left",
          touchClock: 0,
          lastCarryX: null,
          kickAction: null,
          ballDecision: null,
          ballDecisionCool: 0,
          torsoLean: 0,
          catchHand: null,
          behaviorEpisode: null,
          learning: learned,
          physiology,
          physicalBody,
          cognition,
          match: {
            touches: 0,
            kicks: 0,
            steals: 0,
            turnovers: 0,
            carries: 0,
            aerials: 0,
            offsides: 0,
            distance: 0,
            energyUsed: 0,
            pressureKicks: 0,
            kickForward: 0,
            kickDistance: 0,
            kickHeight: 0,
            kickRetained: 0,
            carryRetained: 0,
            forwardGain: 0,
            intents: {},
            gazeOutcomes: {},
          },
        });
      }
      function bodyPoint(p, forward, side, z = 0) {
        const fx = Math.cos(p.body),
          fy = Math.sin(p.body),
          rx = -fy,
          ry = fx;
        return {
          x: p.x + fx * forward + rx * side,
          y: p.y + fy * forward + ry * side,
          z: p.z + z,
        };
      }
      function bodyDimensions(p) {
        const stature = p.physiology.heightCm / 10,
          leg = p.physiology.legLength * 10;
        return {
          stature,
          leg,
          hipZ: stature * 0.53,
          kneeZ: stature * 0.285,
          ankleZ: stature * 0.04,
          shoulderZ: stature * 0.82,
          elbowZ: stature * 0.63,
          wristZ: stature * 0.49,
          handZ: stature * 0.45,
          headControlZ: stature * 1.02,
          keeperOverheadZ: stature * 1.24,
        };
      }
      function updateSkeleton(p, dt) {
        const speed = Math.hypot(p.vx, p.vy),
          moving = clamp(speed / 35, 0, 1),
          turnLoad = clamp(Math.abs(p.ax * p.vy - p.ay * p.vx) / 9000, 0, 0.35),
          bio = p.physiology,
          dims = bodyDimensions(p);
        p.strideRate =
          clamp(
            (0.65 + (speed / 10) * 0.2) * (0.95 / bio.legLength),
            0.55,
            2.3,
          ) * (0.9 + 0.1 * bio.neuromuscular);
        p.stride += dt * p.strideRate;
        p.torsoLean = clamp(
          (speed / 82) * 0.22 + (1 - bio.coreStrength) * 0.05,
          0,
          0.28,
        );
        p.balance = clamp(
          (1 - Math.hypot(p.ax, p.ay) / 260 - turnLoad - (p.z > 0 ? 0.12 : 0)) *
            (0.7 + 0.18 * bio.neuromuscular + 0.12 * bio.coreStrength) *
            (1 - bio.stress * 0.2),
          0.35,
          1,
        );
        for (const side of ["left", "right"]) {
          const L = p.limbs[side],
            previousFoot = { ...L.foot },
            previousHand = { ...L.hand },
            sgn = side === "left" ? -1 : 1,
            phase = p.stride * Math.PI * 2 + (side === "left" ? 0 : Math.PI),
            swing = Math.sin(phase) * moving;
          L.hip = clamp(
            swing * 0.72,
            -0.55 - bio.flexibility * 0.25,
            0.55 + bio.flexibility * 0.25,
          );
          L.knee = clamp(
            0.1 + Math.max(0, -Math.cos(phase)) * moving * 0.72,
            0.05,
            0.85 + bio.flexibility * 0.3,
          );
          L.ankle = clamp(-L.hip * 0.32 - L.knee * 0.18, -0.5, 0.45);
          L.shoulder = clamp(-swing * 0.5, -0.55, 0.55);
          L.elbow = clamp(0.18 + moving * 0.25, 0.1, 0.85);
          L.wrist = clamp(-L.shoulder * 0.18, -0.3, 0.3);
          L.planted = p.z === 0 && (!moving || Math.cos(phase) > -0.15);
          L.hipPos = bodyPoint(p, -0.3, sgn * C.playerBodyR * 0.42, dims.hipZ);
          L.kneePos = bodyPoint(
            p,
            swing * dims.leg * 0.22,
            sgn * C.playerBodyR * 0.34,
            Math.max(dims.ankleZ, dims.kneeZ - L.knee * dims.stature * 0.055),
          );
          L.anklePos = bodyPoint(
            p,
            swing * dims.leg * 0.4,
            sgn * C.playerBodyR * 0.3,
            dims.ankleZ + Math.max(0, -Math.cos(phase)) * moving * dims.stature * 0.035,
          );
          L.foot = bodyPoint(
            p,
            dims.stature * 0.055 + swing * dims.leg * 0.46,
            sgn * C.playerBodyR * 0.32,
            Math.max(0, -Math.cos(phase)) * moving * dims.stature * 0.055,
          );
          if (dt > 0 && (previousFoot.x || previousFoot.y || previousFoot.z)) {
            L.footVelocity = {
              x: (L.foot.x - previousFoot.x) / dt,
              y: (L.foot.y - previousFoot.y) / dt,
              z: (L.foot.z - previousFoot.z) / dt,
            };
          } else L.footVelocity = { x: p.vx, y: p.vy, z: p.vz };
          L.previousFoot = previousFoot;
          L.shoulderPos = bodyPoint(p, -0.3, sgn * C.playerBodyR, dims.shoulderZ);
          L.elbowPos = bodyPoint(p, -swing * dims.stature * 0.08, sgn * C.playerBodyR * 1.16, dims.elbowZ);
          L.wristPos = bodyPoint(p, -swing * dims.stature * 0.13, sgn * C.playerBodyR * 1.2, dims.wristZ);
          L.hand = bodyPoint(p, -swing * dims.stature * 0.15, sgn * C.playerBodyR * 1.18, dims.handZ);
          if (p.role === "GK" && p.keeperReachTarget && !p.protected && dt > 0) {
            const target = {
                x: p.keeperReachTarget.x,
                y: p.keeperReachTarget.y + sgn * 0.45,
                z: p.keeperReachTarget.z,
              },
              dx = target.x - previousHand.x,
              dy = target.y - previousHand.y,
              dz = target.z - previousHand.z,
              distance = Math.hypot(dx, dy, dz),
              maxTravel = (42 + 22 * bio.neuromuscular) * dt,
              fraction = distance > 0 ? Math.min(1, maxTravel / distance) : 1;
            L.hand = {
              x: previousHand.x + dx * fraction,
              y: previousHand.y + dy * fraction,
              z: previousHand.z + dz * fraction,
            };
          }
          L.previousHand = previousHand;
        }
        if (p.protected) {
          for (const side of ["left", "right"]) {
            const L = p.limbs[side],
              sgn = side === "left" ? -1 : 1;
            L.shoulder = 0.45;
            L.elbow = 0.75;
            L.wrist = 0.15;
            L.fingers = 1;
            L.elbowPos = bodyPoint(p, dims.stature * 0.12, sgn * C.playerBodyR * 0.82, dims.shoulderZ * 0.96);
            L.wristPos = bodyPoint(p, dims.stature * 0.22, sgn * C.playerBodyR * 0.5, dims.stature * 0.7);
            L.hand = bodyPoint(p, dims.stature * 0.26, sgn * C.playerBodyR * 0.22, dims.stature * 0.69);
          }
        } else for (const side of ["left", "right"]) p.limbs[side].fingers = 0;
        if (p.kickAction) {
          p.kickAction.time -= dt;
          const K = p.limbs[p.kickAction.foot];
          K.hip = -0.65;
          K.knee = 0.85;
          K.ankle = -0.2;
          if (p.kickAction.time <= 0) executeKick(p);
        }
      }
      function inPen(t, x, y) {
        return (
          y > 340 - C.penHalf &&
          y < 340 + C.penHalf &&
          (defendsLeft(t) ? x < C.penX : x > C.W - C.penX)
        );
      }
      function move(p, dt) {
        p.cool = Math.max(0, p.cool - dt);
        p.think -= dt;
        if (p.think <= 0) {
          p.target = learningController.chooseMovementTarget(p);
          p.think =
            (0.09 + (1 - p.accuracy) * 0.22) *
            (1.25 - 0.5 * p.cognition.reaction) *
            (1 + p.physiology.stress * 0.3);
        }
        if (!p.target) return;
        const bio = p.physiology,
          c = p.cognition,
          ang = Math.atan2(p.target.y - p.y, p.target.x - p.x),
          diff = norm(ang - p.body),
          v = Math.hypot(p.vx, p.vy),
          powerMass = clamp(
            (bio.lowerMuscle * 0.52 +
              bio.neuromuscular * 0.25 +
              bio.anaerobic * 0.23) *
              (70 / bio.massKg),
            0.5,
            1.22,
          ),
          effort = clamp(
            0.78 + 0.4 * p.learning.energyBias - bio.fatigue * 0.24,
            0.55,
            1.16,
          ),
          turn =
            2.1 *
            (0.7 +
              0.15 * bio.neuromuscular +
              0.1 * bio.flexibility +
              0.05 * bio.coreStrength) *
            (1 - clamp(v / 150, 0, 0.58));
        p.body += clamp(diff, -turn * dt, turn * dt);
        const rel = Math.abs(diff),
          reverse = rel < 0.55 ? 1 : rel < 1.5 ? 0.7 : rel < 2.35 ? 0.52 : 0.42,
          availableForceN =
            (rel > 1.5 ? bio.maxBrakingForceN : bio.maxHorizontalForceN) *
            reverse *
            (0.55 + (0.45 * p.stamina) / 100) *
            effort *
            (1 - bio.stress * 0.18),
          acc =
            (availableForceN / bio.massKg) *
            UNITS.unitsPerMetre *
            clamp(powerMass, 0.72, 1.12),
          go = d(p, p.target) > 7 ? 1 : 0;
        p.ax = Math.cos(ang) * acc * go - p.vx * 1.7;
        p.ay = Math.sin(ang) * acc * go - p.vy * 1.7;
        p.vx += p.ax * dt;
        p.vy += p.ay * dt;
        const max =
            bio.maxSpeedMps * UNITS.unitsPerMetre *
            (0.68 + (0.32 * p.stamina) / 100) *
            (0.82 + 0.12 * bio.neuromuscular + 0.06 * bio.aerobic) *
            effort,
          speed = Math.hypot(p.vx, p.vy);
        if (speed > max) {
          p.vx *= max / speed;
          p.vy *= max / speed;
        }
        p.x = clamp(p.x + p.vx * dt, 4, 1046);
        p.y = clamp(p.y + p.vy * dt, 4, 676);
        const load =
          ((speed / max) ** 2 * 0.72 +
            Math.abs(diff) * 0.11 +
            (p.controlBelief.probability > 0.55 ? 0.2 : 0)) *
          (bio.massKg / 70) *
          (1.18 - 0.3 * bio.aerobic);
        p.stamina = clamp(
          p.stamina + (speed < 14 ? bio.recovery * 0.7 : -load) * dt,
          0,
          100,
        );
        bio.lactate = clamp(
          bio.lactate +
            (speed > max * 0.78
              ? (1 - bio.anaerobic) * 0.08
              : -bio.recovery * 0.035) *
              dt,
          0,
          1,
        );
        bio.fatigue = clamp((100 - p.stamina) / 100 + bio.lactate * 0.2, 0, 1);
        bio.stress = clamp(
          bio.stress +
            ((bio.fatigue - 0.45) * 0.018 +
              Math.abs(diff) * 0.002 -
              c.composure * 0.002) *
              dt,
          0,
          1,
        );
        p.match.distance += (speed * dt) / 10;
        p.match.energyUsed += Math.max(0, load * dt);
        p.match.intents[p.intent] = (p.match.intents[p.intent] || 0) + dt;
        if (p.controlBelief.probability > 0.55) {
          p.match.carryForward =
            (p.match.carryForward || 0) +
            (Math.max(0, p.team ? -p.vx : p.vx) * dt) / 10;
        }
      }
      function releaseGK(p) {
        const ang = p.body + (Math.random() - 0.5) * 0.4,
          impulseNs = 0.43 * 22;
        markOffside(p, false);
        p.gkGrip = null;
        p.keeperReachTarget = null;
        Object.assign(ball, {
          vx: ball.vx + Math.cos(ang) * (impulseNs / PHYSICS.ballMassKg) * UNITS.unitsPerMetre,
          vy: ball.vy + Math.sin(ang) * (impulseNs / PHYSICS.ballMassKg) * UNITS.unitsPerMetre,
          vz: ball.vz + 30,
          spinX: -8,
          spinZ: (Math.random() - 0.5) * 8,
          lastTeam: p.team,
          lastPlayer: p,
          lastMethod: "gk-throw",
          deliberate: true,
          decisionPlayer: p,
          decisionTeam: p.team,
          decisionIntent: null,
          decisionContext: null,
          decisionExpectedDelta: 0,
          decisionStartValue: 0,
          decisionX: p.x,
        });
        p.protected = false;
        p.catchHand = null;
        p.hold = 0;
        G.state = "live";
        G.msg = "GKが両手からボールを放した";
      }
      function cMotorDelay(p) {
        return p.cognition?.motorLatencySec ?? 0.16;
      }
      function applyFootBallContact({
        footVelocityMps,
        normal,
        contactOffsetMm,
        footEffectiveMassKg = 6,
        restitution = 0.48,
        friction = 0.52,
      }) {
        const scale = UNITS.metresPerUnit,
          bv = { x: ball.vx * scale, y: ball.vy * scale, z: ball.vz * scale },
          rel = {
            x: footVelocityMps.x - bv.x,
            y: footVelocityMps.y - bv.y,
            z: footVelocityMps.z - bv.z,
          },
          closing = Math.max(0, rel.x * normal.x + rel.y * normal.y + rel.z * normal.z),
          jn = ((1 + restitution) * closing) /
            (1 / PHYSICS.ballMassKg + 1 / footEffectiveMassKg),
          tangent = {
            x: rel.x - closing * normal.x,
            y: rel.y - closing * normal.y,
            z: rel.z - closing * normal.z,
          },
          ts = Math.hypot(tangent.x, tangent.y, tangent.z),
          jt = Math.min(jn * friction, ts /
            (1 / PHYSICS.ballMassKg + 1 / footEffectiveMassKg)),
          j = {
            x: jn * normal.x + (ts ? (jt * tangent.x) / ts : 0),
            y: jn * normal.y + (ts ? (jt * tangent.y) / ts : 0),
            z: jn * normal.z + (ts ? (jt * tangent.z) / ts : 0),
          },
          lateralM = contactOffsetMm.lateral / 1000,
          verticalM = contactOffsetMm.vertical / 1000,
          r = {
            x: -normal.x * PHYSICS.ballRadiusM - normal.y * lateralM,
            y: -normal.y * PHYSICS.ballRadiusM + normal.x * lateralM,
            z: verticalM,
          },
          torqueX = r.y * j.z - r.z * j.y,
          torqueZ = r.x * j.y - r.y * j.x,
          invBall = 1 / PHYSICS.ballMassKg;
        return {
          vx: (bv.x + j.x * invBall) * UNITS.unitsPerMetre,
          vy: (bv.y + j.y * invBall) * UNITS.unitsPerMetre,
          vz: (bv.z + j.z * invBall) * UNITS.unitsPerMetre,
          spinX: ball.spinX + torqueX / PHYSICS.ballMomentKgM2,
          spinZ: ball.spinZ + torqueZ / PHYSICS.ballMomentKgM2,
          impulseNs: jn,
          contactSeconds: PHYSICS.footBallContactSeconds,
          averageForceN: jn / PHYSICS.footBallContactSeconds,
          peakForceN:
            (Math.PI / 2) * (jn / PHYSICS.footBallContactSeconds),
        };
      }
      function registerBallContact(p, part, result, point, normal) {
        const previous = ball.lastPlayer,
          event = {
            time: G.senseTime,
            playerId: p.id,
            team: p.team,
            part,
            point: { x: point.x, y: point.y, z: point.z },
            normal: { ...normal },
            impulseNs: result.impulseNs,
            contactSeconds: result.contactSeconds,
            averageForceN: result.averageForceN,
            peakForceN: result.peakForceN,
            ballVelocity: { x: result.vx, y: result.vy, z: result.vz },
          };
        if (previous && previous.team !== p.team) {
          p.match.steals++;
          previous.match.turnovers++;
        }
        if (ball.decisionPlayer && ball.decisionPlayer !== p) resolveKickControl(p);
        ball.lastTeam = p.team;
        ball.lastPlayer = p;
        if (!p.kickAction)
          ball.lastMethod = part.startsWith("hand") ? "gk-touch" : "touch";
        ball.deliberate = Boolean(p.kickAction);
        ball.lastContactAt = G.senseTime;
        ball.contactEvents.push(event);
        if (ball.contactEvents.length > 48) ball.contactEvents.shift();
        p.ballContactHistory.push(event);
        if (p.ballContactHistory.length > 24) p.ballContactHistory.shift();
        p.contactSense.push({
          sensedAt: G.senseTime,
          sourceId: "ball",
          part,
          normalX: -normal.x,
          normalY: -normal.y,
          intensity: result.impulseNs,
        });
        if (p.contactSense.length > 16) p.contactSense.shift();
        p.match.touches++;
        G1Audit.event({
          eventType: "ball-contact",
          representedAt: G.senseTime,
          phase: "ball-contact",
          primaryEntityId: p.id,
          secondaryEntityId: "ball",
          payload: {
            team: p.team,
            part,
            pointX: point.x,
            pointY: point.y,
            pointZ: point.z,
            impulseNs: result.impulseNs,
          },
        });
      }
      function kick(p, planned = null) {
        if (
          p.cool ||
          p.kickAction ||
          (d(p, ball) > 12 && !p.restartExempt)
        )
          return;
        const intent = planned?.intent || chooseKickIntent(p),
          aim = planned?.aim || chooseKickAim(p, intent),
          desired = Math.atan2(aim.y - p.y, aim.x - p.x),
          rel = norm(desired - p.body),
          outside = rel < 0 ? "left" : "right",
          preferred = Math.abs(rel) > 0.7 ? outside : p.ballFoot,
          other = preferred === "left" ? "right" : "left",
          foot =
            p.limbs[preferred].motorCalibration + 0.08 >=
            p.limbs[other].motorCalibration
              ? preferred
              : other;
        p.ballFoot = foot;
        p.kickIntent = intent;
        p.intent = intent;
        p.supportFoot = foot === "left" ? "right" : "left";
        p.limbs[p.supportFoot].planted = true;
        p.kickAction = {
          foot,
          aim: { x: aim.x, y: aim.y },
          pressure: perceivedPressure(p),
          time: cMotorDelay(p) + (1 - p.limbs[foot].motorCalibration) * 0.06,
          method: p.restartExempt || "kick",
          exempt: ["goal-kick", "throw", "corner"].includes(p.restartExempt),
          intent,
          contactOffsetMm: {
            lateral:
              (foot === "left" ? -1 : 1) *
              (4 + 18 * p.learning.kickHeightBias),
            vertical: -12 + 28 * p.learning.kickHeightBias,
          },
        };
        p.touchClock = 0;
        p.lastCarryX = p.x;
      }
      function executeKick(p) {
        const action = p.kickAction;
        if (!action) {
          p.kickAction = null;
          return;
        }
        const L = p.limbs[action.foot],
          bio = p.physiology,
          c = p.cognition,
          P = p.learning,
          desired = Math.atan2(action.aim.y - p.y, action.aim.x - p.x),
          alignment = Math.max(0, Math.cos(norm(desired - p.body))),
          quality = clamp(
            p.accuracy *
              (0.58 + 0.32 * L.motorCalibration + 0.1 * c.composure) *
              p.balance *
              (0.72 + 0.28 * bio.neuromuscular) *
              (1 - bio.stress * 0.22) *
              (0.7 + 0.3 * alignment),
            0.18,
            0.99,
          ),
          ang = desired + (Math.random() - 0.5) * (1 - quality) * 0.58,
          localLegForce = clamp(
            0.82 + 0.2 * L.muscleQuality - 0.25 * L.fatigue,
            0.62,
            1.05,
          ),
          targetDistance = d(p, action.aim),
          intendedPower =
            action.intent === "pass"
              ? clamp(72 + targetDistance * 0.52, 88, 245)
              : action.intent === "shoot"
                ? 225 + 72 * P.kickDistanceBias
                : 105 + 170 * P.kickDistanceBias,
          power =
            (intendedPower + Math.random() * 18) *
            (0.72 + 0.28 * L.motorCalibration) *
            (0.78 + 0.22 * p.balance) *
            clamp((0.8 + 0.3 * bio.lowerMuscle) * (70 / bio.massKg), 0.7, 1.2) *
            localLegForce,
          liftChance =
            action.method === "kickoff"
              ? 0.015
              : action.intent === "pass"
                ? 0.04 + 0.28 * P.kickHeightBias
                : 0.06 + 0.62 * P.kickHeightBias,
          lift =
            Math.random() < liftChance
              ? 10 + 38 * P.kickHeightBias + Math.random() * 8
              : 2 + 5 * P.kickHeightBias,
          contact = L.foot,
          side = action.foot === "left" ? -1 : 1,
          forward = Math.max(0, Math.cos(norm(ang - (p.team ? Math.PI : 0)))),
          context = intentContextFeatures(
            p,
            p.x,
            action.pressure,
            [...p.memory.values()].filter((m) => m.team === p.team).length,
          ),
          expectedDelta = predictIntentDelta(p, action.intent, context),
          startValue = teamStateValue(p.team);
        const contactGap = Math.hypot(
          contact.x - ball.x,
          contact.y - ball.y,
          contact.z - ball.z,
        );
        if (contactGap > 2.9) {
          p.kickAction = null;
          p.cool = 0.18;
          G.msg = "足がボールに届かず空振り";
          return;
        }
        const horizontalFootMps = power * UNITS.metresPerUnit,
          verticalFootMps = Math.max(0.15, lift * UNITS.metresPerUnit),
          normalLength = Math.hypot(horizontalFootMps, verticalFootMps),
          contactResult = applyFootBallContact({
            footVelocityMps: {
              x: Math.cos(ang) * horizontalFootMps,
              y: Math.sin(ang) * horizontalFootMps,
              z: verticalFootMps,
            },
            normal: {
              x: (Math.cos(ang) * horizontalFootMps) / normalLength,
              y: (Math.sin(ang) * horizontalFootMps) / normalLength,
              z: verticalFootMps / normalLength,
            },
            contactOffsetMm: action.contactOffsetMm,
            footEffectiveMassKg: 4.5 + 3 * L.muscleQuality,
          });
        markOffside(p, action.exempt);
        Object.assign(ball, {
          vx: contactResult.vx,
          vy: contactResult.vy,
          vz: contactResult.vz,
          spinZ: contactResult.spinZ,
          spinX: contactResult.spinX,
          lastContactOffsetMm: { ...action.contactOffsetMm },
          lastContactImpulseNs: contactResult.impulseNs,
          lastTeam: p.team,
          lastPlayer: p,
          lastMethod: action.method,
          deliberate: true,
          decisionPlayer: p,
          decisionTeam: p.team,
          decisionIntent: action.intent,
          decisionContext: context,
          decisionExpectedDelta: expectedDelta,
          decisionStartValue: startValue,
          decisionX: p.x,
        });
        registerBallContact(
          p,
          "foot-" + action.foot,
          contactResult,
          contact,
          {
            x: (Math.cos(ang) * horizontalFootMps) / normalLength,
            y: (Math.sin(ang) * horizontalFootMps) / normalLength,
            z: verticalFootMps / normalLength,
          },
        );
        L.lastBallContactAt = G.senseTime;
        L.hip = 0.78;
        L.load = clamp(L.load + 0.3, 0, 1.4);
        L.fatigue = clamp(
          L.fatigue + 0.0025 * (power / 280) * (bio.massKg / 70),
          0,
          1,
        );
        p.match.kicks++;
        p.match.pressureKicks += action.pressure;
        p.match.kickForward += forward;
        p.match.kickDistance += clamp(power / 300, 0, 1);
        p.match.kickHeight += clamp(lift / 55, 0, 1);
        p.match.intents[action.intent] =
          (p.match.intents[action.intent] || 0) + 1;
        L.knee = 0.2;
        L.ankle = 0.28;
        p.kickAction = null;
        p.restartExempt = null;
        p.cool = 0.65;
        p.stamina = clamp(
          p.stamina - (0.25 + (0.25 * power) / 280) * (bio.massKg / 70),
          0,
          100,
        );
      }
      function throwIn(p, planned = null) {
        const choice = planned || restartPassChoice(p, "throw"),
          aim = choice.aim,
          ang = Math.atan2(aim.y - p.y, aim.x - p.x),
          release = bodyPoint(p, 2.5, 0, 10),
          distance = d(p, aim),
          power = clamp(82 + distance * 0.34, 92, 178),
          lift = clamp(16 + distance * 0.075, 18, 38),
          context = intentContextFeatures(
            p,
            p.x,
            perceivedPressure(p),
            rememberedPlayers(p, p.team).length,
          ),
          expected = predictIntentDelta(p, "pass", context);
        markOffside(p, true);
        for (const side of ["left", "right"]) {
          const L = p.limbs[side];
          L.planted = true;
          L.shoulder = 0.7;
          L.elbow = 0.9;
          L.wrist = 0.2;
          L.fingers = 0;
        }
        Object.assign(ball, {
          x: release.x,
          y: release.y,
          z: release.z,
          vx: Math.cos(ang) * power,
          vy: Math.sin(ang) * power,
          vz: lift,
          spinX: -10,
          spinZ: 0,
          lastTeam: p.team,
          lastPlayer: p,
          lastMethod: "throw",
          deliberate: true,
          decisionPlayer: p,
          decisionTeam: p.team,
          decisionIntent: "pass",
          decisionContext: context,
          decisionExpectedDelta: expected,
          decisionStartValue: teamStateValue(p.team),
          decisionX: p.x,
        });
        p.kickIntent = "pass";
        p.ballDecision = {
          action: "throw",
          intent: "pass",
          utility: choice.utility,
          receiver: choice.receiver,
        };
        p.match.intents.pass = (p.match.intents.pass || 0) + 1;
        p.restartExempt = null;
        p.cool = 0.8;
        p.stamina = clamp(p.stamina - 0.25, 0, 100);
      }
      function jump(p, dt) {
        p.jumpCool = Math.max(0, p.jumpCool - dt);
        const bio = p.physiology,
          dims = bodyDimensions(p),
          close = d(p, ball) < 26 + 12 * p.learning.aerialBias,
          launchSpeed =
            bio.jumpLaunchSpeedMps * UNITS.unitsPerMetre *
            (1 - bio.fatigue * 0.2),
          maxRise = (launchSpeed * launchSpeed) / (2 * C.gravity),
          standingReach = p.role === "GK" ? dims.keeperOverheadZ : dims.stature,
          reachable =
            ball.z > dims.stature * 0.72 &&
            ball.z < standingReach + maxRise + p.z;
        if (
          close &&
          reachable &&
          p.jumpCool === 0 &&
          p.stamina > 12
        ) {
          p.intent = "aerial";
          p.vz = launchSpeed;
          p.jumpCool = 1.1;
          p.stamina -= 1.4 * (bio.massKg / 70);
          p.match.aerials++;
        }
        p.z += p.vz * dt;
        p.vz -= C.gravity * dt;
        if (p.z <= 0) {
          p.z = 0;
          p.vz = Math.max(0, p.vz);
        }
      }
      function resolveFootBallContact(p, side, dt) {
        const L = p.limbs[side],
          point = L.foot,
          dx = ball.x - point.x,
          dy = ball.y - point.y,
          dz = ball.z - point.z,
          distance = Math.hypot(dx, dy, dz),
          minDistance =
            (PHYSICS.ballRadiusM + PHYSICS.footRadiusM) *
            UNITS.unitsPerMetre,
          previousBall = ball.previousPosition || ball,
          previousFoot = L.previousFoot || point,
          relativeStart = {
            x: previousBall.x - previousFoot.x,
            y: previousBall.y - previousFoot.y,
            z: previousBall.z - previousFoot.z,
          },
          relativeTravel = {
            x: dx - relativeStart.x,
            y: dy - relativeStart.y,
            z: dz - relativeStart.z,
          },
          travelSq =
            relativeTravel.x * relativeTravel.x +
            relativeTravel.y * relativeTravel.y +
            relativeTravel.z * relativeTravel.z,
          sweepT = travelSq > 1e-9
            ? clamp(
                -(
                  relativeStart.x * relativeTravel.x +
                  relativeStart.y * relativeTravel.y +
                  relativeStart.z * relativeTravel.z
                ) / travelSq,
                0,
                1,
              )
            : 1,
          closest = {
            x: relativeStart.x + relativeTravel.x * sweepT,
            y: relativeStart.y + relativeTravel.y * sweepT,
            z: relativeStart.z + relativeTravel.z * sweepT,
          },
          closestDistance = Math.hypot(closest.x, closest.y, closest.z),
          sweptHit = closestDistance <= minDistance;
        if (
          distance > minDistance && !sweptHit ||
          G.senseTime - L.lastBallContactAt < PHYSICS.footBallContactSeconds
        )
          return false;
        if (G.offside?.team === p.team && G.offside.candidates.has(p.id)) {
          offsideOffence(p);
          return false;
        }
        if (G.offside && G.offside.team !== p.team) G.offside = null;
        const contactVector = distance <= minDistance
            ? { x: dx, y: dy, z: dz }
            : closest,
          contactDistance = Math.hypot(
            contactVector.x,
            contactVector.y,
            contactVector.z,
          ),
          normal = contactDistance > 1e-6
            ? {
                x: contactVector.x / contactDistance,
                y: contactVector.y / contactDistance,
                z: contactVector.z / contactDistance,
              }
            : Math.hypot(relativeStart.x, relativeStart.y, relativeStart.z) > 1e-6
              ? {
                  x: relativeStart.x / Math.hypot(relativeStart.x, relativeStart.y, relativeStart.z),
                  y: relativeStart.y / Math.hypot(relativeStart.x, relativeStart.y, relativeStart.z),
                  z: relativeStart.z / Math.hypot(relativeStart.x, relativeStart.y, relativeStart.z),
                }
            : { x: Math.cos(p.body), y: Math.sin(p.body), z: 0 },
          lateralMm =
            ((point.x - p.x) * -normal.y + (point.y - p.y) * normal.x) *
            UNITS.metresPerUnit *
            1000,
          result = applyFootBallContact({
            footVelocityMps: {
              x: L.footVelocity.x * UNITS.metresPerUnit,
              y: L.footVelocity.y * UNITS.metresPerUnit,
              z: L.footVelocity.z * UNITS.metresPerUnit,
            },
            normal,
            contactOffsetMm: {
              lateral: clamp(lateralMm, -90, 90),
              vertical: clamp(dz * UNITS.metresPerUnit * 1000, -90, 90),
            },
            footEffectiveMassKg: 4.5 + 3 * L.muscleQuality,
            friction: PHYSICS.footBallFriction,
            restitution: 0.34 + 0.18 * Math.abs(L.ankle),
          });
        Object.assign(ball, {
          vx: result.vx,
          vy: result.vy,
          vz: result.vz,
          spinX: result.spinX,
          spinZ: result.spinZ,
        });
        if (distance > minDistance && sweptHit) {
          const footAtContact = {
            x: previousFoot.x + (point.x - previousFoot.x) * sweepT,
            y: previousFoot.y + (point.y - previousFoot.y) * sweepT,
            z: previousFoot.z + (point.z - previousFoot.z) * sweepT,
          };
          ball.x = footAtContact.x + normal.x * (minDistance + 0.01);
          ball.y = footAtContact.y + normal.y * (minDistance + 0.01);
          ball.z = Math.max(0, footAtContact.z + normal.z * (minDistance + 0.01));
        } else {
          const correction = Math.max(0, minDistance - distance) + 0.01;
          ball.x += normal.x * correction;
          ball.y += normal.y * correction;
          ball.z = Math.max(0, ball.z + normal.z * correction);
        }
        L.lastBallContactAt = G.senseTime;
        ball.contacts.push({
          playerId: p.id,
          part: "foot-" + side,
          point: { ...point },
          normal: { ...normal },
          impulseNs: result.impulseNs,
        });
        if (result.impulseNs <= 0.005) return true;
        p.ballFoot = side;
        p.supportFoot = side === "left" ? "right" : "left";
        p.ballDecisionCool = 0.12 + (1 - p.cognition.reaction) * 0.16;
        registerBallContact(p, "foot-" + side, result, point, normal);
        return true;
      }
      function beginKeeperGrip(p) {
        if (
          ball.deliberate &&
          ball.lastTeam === p.team &&
          ball.lastPlayer !== p
        ) {
          indirect(p.team, ball.x, ball.y);
          return false;
        }
        p.gkGrip = { beganAt: G.senseTime, lastContactAt: G.senseTime };
        p.keeperReachTarget = null;
        p.protected = true;
        p.hold = 0;
        p.match.catches = (p.match.catches || 0) + 1;
        G.state = "gk-hold";
        G.msg = "GKが両手の接触力で保持：8秒保護";
        return true;
      }
      function applyKeeperGrip(p, dt) {
        const a = p.limbs.left.hand,
          b = p.limbs.right.hand,
          target = {
            x: (a.x + b.x) / 2,
            y: (a.y + b.y) / 2,
            z: Math.max(9, (a.z + b.z) / 2),
          },
          ex = (target.x - ball.x) * UNITS.metresPerUnit,
          ey = (target.y - ball.y) * UNITS.metresPerUnit,
          ez = (target.z - ball.z) * UNITS.metresPerUnit,
          relVx = p.vx * UNITS.metresPerUnit - ball.vx * UNITS.metresPerUnit,
          relVy = p.vy * UNITS.metresPerUnit - ball.vy * UNITS.metresPerUnit,
          relVz = p.vz * UNITS.metresPerUnit - ball.vz * UNITS.metresPerUnit,
          arms =
            (p.limbs.left.armMuscleQuality + p.limbs.right.armMuscleQuality) / 2,
          maxForce = 420 + 260 * arms,
          raw = {
            x: PHYSICS.gripStiffnessNPerM * ex + PHYSICS.gripDampingNsPerM * relVx,
            y: PHYSICS.gripStiffnessNPerM * ey + PHYSICS.gripDampingNsPerM * relVy,
            z: PHYSICS.gripStiffnessNPerM * ez + PHYSICS.gripDampingNsPerM * relVz,
          },
          forceLength = Math.hypot(raw.x, raw.y, raw.z) || 1,
          scale = Math.min(1, maxForce / forceLength),
          toUnits = (dt / PHYSICS.ballMassKg) * UNITS.unitsPerMetre;
        ball.vx += raw.x * scale * toUnits;
        ball.vy += raw.y * scale * toUnits;
        ball.vz += raw.z * scale * toUnits;
        ball.contacts.push(
          { playerId: p.id, part: "hand-left", point: { ...a } },
          { playerId: p.id, part: "hand-right", point: { ...b } },
        );
        p.gkGrip.lastContactAt = G.senseTime;
        p.hold += dt;
        if (d(ball, target) > 32 || !inPen(p.team, p.x, p.y)) releaseGK(p);
        else if (p.hold > RULEBOOK.keeperControlSeconds) {
          p.gkGrip = null;
          p.protected = false;
          p.catchHand = null;
          restart(
            RULEBOOK.keeperTimeSanction,
            1 - p.team,
            defendsLeft(p.team) ? 0 : C.W,
            p.y < C.H / 2 ? 0 : C.H,
          );
          G.msg = "GKの8秒超過：相手コーナーキック";
        }
      }
      function resolveKeeperBallContact(p, dt) {
        if (p.gkGrip) {
          applyKeeperGrip(p, dt);
          return true;
        }
        if (p.role !== "GK") return false;
        if (
          !inPen(p.team, ball.x, ball.y) ||
          d(p, ball) >= 14 ||
          ball.z >= bodyDimensions(p).keeperOverheadZ + p.z
        ) {
          p.keeperReachTarget = null;
          return false;
        }
        p.keeperReachTarget = { x: ball.x, y: ball.y, z: ball.z };
        const hands = [p.limbs.left.hand, p.limbs.right.hand],
          handContactDistance =
            (PHYSICS.ballRadiusM + PHYSICS.handRadiusM) *
            UNITS.unitsPerMetre,
          hand = hands.reduce((a, h) => {
            const ad = Math.hypot(a.x - ball.x, a.y - ball.y, a.z - ball.z),
              hd = Math.hypot(h.x - ball.x, h.y - ball.y, h.z - ball.z);
            return hd < ad ? h : a;
          }),
          handDistance = Math.hypot(
            hand.x - ball.x,
            hand.y - ball.y,
            hand.z - ball.z,
          );
        if (handDistance > handContactDistance) return false;
        const speed = Math.hypot(ball.vx, ball.vy, ball.vz),
          arms =
            (p.limbs.left.armMuscleQuality + p.limbs.right.armMuscleQuality) / 2,
          catchLimit = 150 + 130 * arms;
        if (speed <= catchLimit && learningController.requestKeeperCatch(p))
          return beginKeeperGrip(p);
        const away = Math.atan2(ball.y - p.y, ball.x - p.x),
          normal = { x: Math.cos(away), y: Math.sin(away), z: 0.18 },
          result = applyFootBallContact({
            footVelocityMps: { x: p.vx * 0.1, y: p.vy * 0.1, z: 1.5 },
            normal,
            contactOffsetMm: { lateral: 0, vertical: 25 },
            footEffectiveMassKg: 3.5,
            restitution: 0.22,
            friction: 0.68,
          });
        Object.assign(ball, result);
        registerBallContact(p, "hand-parry", result, hand, normal);
        p.match.parries = (p.match.parries || 0) + 1;
        G.msg = "GKが強いボールを手で弾いた";
        return true;
      }
      function resolvePlayerBallContacts(dt) {
        ball.contacts = [];
        const protectedKeeper = G.teams
          .flat()
          .find((q) => q.protected && q.gkGrip);
        for (const p of G.teams.flat()) {
          if (resolveKeeperBallContact(p, dt)) continue;
          if (protectedKeeper && protectedKeeper.team !== p.team) continue;
          resolveFootBallContact(p, "left", dt);
          resolveFootBallContact(p, "right", dt);
        }
      }
      function updateLimbFatigue(dt) {
        for (const p of G.teams.flat()) {
          const speed = Math.hypot(p.vx, p.vy),
            moving = clamp(speed / 82, 0, 1),
            bio = p.physiology;
          p.balance = clamp(
            p.balance + (1 - p.balance) * (0.55 + 0.65 * bio.coreStrength) * dt,
            0,
            1,
          );
          let total = 0;
          for (const side of ["left", "right"]) {
            const L = p.limbs[side],
              turnShare = clamp(
                Math.abs(p.ax * p.vy - p.ay * p.vx) / 7000,
                0,
                0.35,
              ),
              ballLoad =
                G.senseTime - L.lastBallContactAt < 0.12 ? 0.12 : 0,
              kickLoad = p.kickAction?.foot === side ? 0.28 : 0;
            L.load = clamp(
              moving * (L.planted ? 0.72 : 0.46) +
                Math.abs(L.hip) * 0.16 +
                Math.abs(L.knee) * 0.12 +
                turnShare +
                ballLoad +
                kickLoad,
              0,
              1.4,
            );
            const work =
                L.load *
                (1.08 - 0.24 * L.muscleQuality) *
                (1 - 0.5 * bio.recovery),
              rest = speed < 14 && !p.kickAction ? bio.recovery * 0.018 : 0;
            L.fatigue = clamp(L.fatigue + (work * 0.004 - rest) * dt, 0, 1);
            const holdLoad = p.protected ? 0.48 : 0,
              balanceLoad = moving * (0.12 + Math.abs(p.torsoLean) * 0.32),
              jumpLoad = p.z > 1 ? 0.22 : 0;
            L.armLoad = clamp(
              balanceLoad +
                holdLoad +
                jumpLoad +
                Math.abs(L.shoulder) * 0.1 +
                Math.abs(L.elbow) * 0.06,
              0,
              1.15,
            );
            const armWork =
                L.armLoad *
                (1.08 - 0.22 * L.armMuscleQuality) *
                (1 - 0.5 * bio.recovery),
              armRest = speed < 10 && !p.protected ? bio.recovery * 0.022 : 0;
            L.armFatigue = clamp(
              L.armFatigue + (armWork * 0.003 - armRest) * dt,
              0,
              1,
            );
            total += L.fatigue + L.armFatigue * 0.22;
          }
          bio.fatigue = clamp(Math.max(bio.fatigue, total * 0.28), 0, 1);
        }
      }
      function resolvePlayerContacts() {
        const ps = G.teams.flat();
        for (let i = 0; i < ps.length; i++)
          for (let j = i + 1; j < ps.length; j++) {
            const a = ps[i],
              b = ps[j],
              dz = Math.abs(a.z - b.z),
              min = C.playerBodyR * 2 * (dz > 8 ? 0.55 : 1),
              dx = b.x - a.x,
              dy = b.y - a.y,
              dist = Math.hypot(dx, dy);
            if (dist >= min) continue;
            const nx = dist > 0.01 ? dx / dist : Math.cos((i * 17 + j) * 1.7),
              ny = dist > 0.01 ? dy / dist : Math.sin((i * 17 + j) * 1.7),
              overlap = min - dist,
              ia = 1 / a.physiology.massKg,
              ib = 1 / b.physiology.massKg,
              sum = ia + ib,
              shareA = ia / sum,
              shareB = ib / sum;
            a.x = clamp(a.x - nx * overlap * shareA, 4, 1046);
            a.y = clamp(a.y - ny * overlap * shareA, 4, 676);
            b.x = clamp(b.x + nx * overlap * shareB, 4, 1046);
            b.y = clamp(b.y + ny * overlap * shareB, 4, 676);
            const closing = (b.vx - a.vx) * nx + (b.vy - a.vy) * ny,
              impact = clamp(-closing / 82 + overlap / min, 0, 1.5);
            if (closing < 0) {
              const impulse = (-closing * 0.38) / sum;
              a.vx -= impulse * nx * ia;
              a.vy -= impulse * ny * ia;
              b.vx += impulse * nx * ib;
              b.vy += impulse * ny * ib;
            }
            for (const p of [a, b]) {
              const other = p === a ? b : a;
              p.contactSense.push({
                sensedAt: G.senseTime,
                sourceId: other.id,
                normalX: p === a ? -nx : nx,
                normalY: p === a ? -ny : ny,
                intensity: impact,
              });
              if (p.contactSense.length > 16) p.contactSense.shift();
              const arms =
                  (p.limbs.left.armMuscleQuality +
                    p.limbs.right.armMuscleQuality) /
                  2,
                brace = clamp(
                  p.physiology.coreStrength * 0.6 + arms * 0.4,
                  0.35,
                  1,
                );
              p.balance = clamp(
                p.balance - impact * (1 - brace * 0.55) * 0.34,
                0,
                1,
              );
              p.torsoLean = clamp(
                p.torsoLean + (p === a ? -1 : 1) * impact * 0.22,
                -0.7,
                0.7,
              );
              p.limbs.left.armFatigue = clamp(
                p.limbs.left.armFatigue + impact * 0.0015,
                0,
                1,
              );
              p.limbs.right.armFatigue = clamp(
                p.limbs.right.armFatigue + impact * 0.0015,
                0,
                1,
              );
              p.physiology.stress = clamp(
                p.physiology.stress +
                  impact * (1 - p.cognition.composure) * 0.006,
                0,
                1,
              );
            }
          }
      }
      function celebrationAI(dt) {
        const c = G.celebration;
        if (!c) return;
        const hero = c.scorer,
          corner = {
            x: attackDirection(c.team) > 0 ? 1005 : 45,
            y: ball.y < 340 ? 55 : 625,
          };
        for (const p of G.teams.flat()) {
          let aim;
          if (p.team === c.team) {
            const a = p.no * 0.9,
              r = p === hero ? 0 : 20 + (p.no % 3) * 6;
            aim =
              p === hero
                ? corner
                : { x: hero.x + Math.cos(a) * r, y: hero.y + Math.sin(a) * r };
            if ((p === hero || p.no % 4 === 0) && p.z === 0)
              p.vz = Math.max(p.vz, 22);
          } else aim = { x: p.x, y: p.y };
          const ang = Math.atan2(aim.y - p.y, aim.x - p.x),
            go = d(p, aim) > 5 ? 1 : 0;
          p.body += clamp(norm(ang - p.body), -3 * dt, 3 * dt);
          p.vx += (Math.cos(ang) * 70 * go - p.vx * 2.4) * dt;
          p.vy += (Math.sin(ang) * 70 * go - p.vy * 2.4) * dt;
          p.x = clamp(p.x + p.vx * dt, 4, 1046);
          p.y = clamp(p.y + p.vy * dt, 4, 676);
          p.z = Math.max(0, p.z + p.vz * dt);
          p.vz -= C.gravity * dt;
          if (p.z === 0) p.vz = 0;
          updateSkeleton(p, dt);
        }
      }
      function updateBall(dt, applyRules = true) {
        if (G.state === "celebration") return;
        const oldX = ball.x,
          horizontal = Math.hypot(ball.vx, ball.vy),
          airborne = ball.z > 0 || ball.vz > 0;
        if (dt > 0) {
          ball.previousPosition = { x: ball.x, y: ball.y, z: ball.z };
          if (airborne) {
            const speed = Math.hypot(ball.vx, ball.vy, ball.vz),
              speedMps = speed * UNITS.metresPerUnit,
              // A stitched football crosses a drag crisis; a small piecewise Cd
              // is more faithful than one arbitrary exponential coefficient.
              cd = speedMps < 12 ? 0.45 : speedMps < 25 ? 0.3 : PHYSICS.dragCoefficient,
              dragAccMps2 =
                (0.5 * PHYSICS.airDensityKgM3 * cd * PHYSICS.ballAreaM2 *
                  speedMps * speedMps) /
                PHYSICS.ballMassKg,
              drag =
                speedMps > 0
                  ? Math.max(0, 1 - (dragAccMps2 / speedMps) * dt)
                  : 1,
              ox = ball.vx,
              oy = ball.vy,
              curve = 0.0042 * ball.spinZ * dt;
            ball.vx = (ox - oy * curve) * drag;
            ball.vy = (oy + ox * curve) * drag;
            ball.vz =
              (ball.vz - C.gravity * dt - ball.spinX * horizontal * 0.002 * dt) *
              drag;
          } else if (horizontal > 0) {
            const rollingFriction = C.gravity * PHYSICS.rollingResistance,
              horizontalMps = horizontal * UNITS.metresPerUnit,
              airDrag =
                ((0.5 * PHYSICS.airDensityKgM3 * 0.45 * PHYSICS.ballAreaM2 *
                  horizontalMps * horizontalMps) /
                  PHYSICS.ballMassKg) *
                UNITS.unitsPerMetre,
              decel = (rollingFriction + airDrag) * dt,
              scale = Math.max(0, (horizontal - decel) / horizontal),
              curve = 0.0008 * ball.spinZ * dt;
            const ox = ball.vx,
              oy = ball.vy;
            ball.vx = (ox - oy * curve) * scale;
            ball.vy = (oy + ox * curve) * scale;
          }
          ball.x += ball.vx * dt;
          ball.y += ball.vy * dt;
          ball.z += ball.vz * dt;
          ball.spinX *= Math.exp(-(airborne ? 0.38 : 1.5) * dt);
          ball.spinZ *= Math.exp(-(airborne ? 0.32 : 1.2) * dt);
        }
        if (ball.z <= 0) {
          ball.z = 0;
          if (ball.vz < -2) {
            ball.vz = -ball.vz * PHYSICS.groundRestitution;
            ball.vx *= PHYSICS.groundTangentialRetention;
            ball.vy *= PHYSICS.groundTangentialRetention;
            ball.spinX *= -0.42;
          } else ball.vz = 0;
        }
        // Clock-only rehearsal may exercise ball integration without awarding official goals.
        if (!applyRules) return;
        const top = 340 - C.goalW / 2,
          bottom = 340 + C.goalW / 2,
          crossedLeft = ball.x < -C.ballR,
          crossedRight = ball.x > C.W + C.ballR,
          mouth =
            ball.y - C.ballR > top &&
            ball.y + C.ballR < bottom &&
            ball.z + C.ballR < C.goalH;
        if ((oldX >= 0 && ball.x < 0) || (oldX <= C.W && ball.x > C.W)) {
          const nearPost =
              Math.abs(ball.y - top) < C.ballR * 1.6 ||
              Math.abs(ball.y - bottom) < C.ballR * 1.6,
            nearBar =
              ball.y > top &&
              ball.y < bottom &&
              Math.abs(ball.z - C.goalH) < C.ballR * 1.6;
          if (nearPost || nearBar) {
            ball.vx *= -0.72;
            ball.spinZ *= -0.55;
            ball.x = clamp(ball.x, 0, C.W);
            return;
          }
        }
        if (crossedLeft || crossedRight) {
          const left = crossedLeft,
            def = G.teams.findIndex((_, team) =>
              left ? defendsLeft(team) : !defendsLeft(team),
            );
          if (mouth) {
            const directOpponent =
                (ball.lastMethod === "gk-throw" ||
                  ball.lastMethod === "throw" ||
                  ball.lastMethod === "ifk") &&
                ball.lastTeam !== def,
              directOwn =
                ["throw", "goal-kick", "corner", "kickoff", "ifk"].includes(
                  ball.lastMethod,
                ) && ball.lastTeam === def;
            if (directOpponent) restart("goal-kick", def, left ? 55 : 995, 340);
            else if (directOwn)
              restart(
                "corner",
                1 - def,
                left ? 4 : 1046,
                ball.y < 340 ? 4 : 676,
              );
            else goal(1 - def);
            return;
          }
          if (ball.lastTeam === def)
            restart("corner", 1 - def, left ? 4 : 1046, ball.y < 340 ? 4 : 676);
          else restart("goal-kick", def, left ? 55 : 995, 340);
          return;
        }
        if (ball.y < -C.ballR || ball.y > C.H + C.ballR)
          restart(
            "throw",
            1 - ball.lastTeam,
            clamp(ball.x, 4, 1046),
            ball.y < 0 ? 4 : 676,
          );
      }
      function createG1Observability() {
        const rank = { off: 0, T0: 1, T1: 2, T2: 3 },
          capacity = 4096;
        let mode = "off",
          traceId = "g1-trace-0001",
          sequence = 0,
          revision = 0,
          inputRevision = 0,
          dropped = 0,
          records = [];
        function append(record, minimum = "T0") {
          if (rank[mode] < rank[minimum]) return;
          const event = Object.freeze({
            trace_id: traceId,
            event_id: traceId + ":" + String(sequence++).padStart(8, "0"),
            level: mode,
            event_type: record.eventType,
            represented_at: record.representedAt,
            created_at: record.createdAt ?? record.representedAt,
            phase: record.phase || "unspecified",
            input_revision: inputRevision,
            output_revision: revision,
            parent_event_ids: Object.freeze([...(record.parentEventIds || [])]),
            primary_entity_id: record.primaryEntityId ?? null,
            secondary_entity_id: record.secondaryEntityId ?? null,
            payload: Object.freeze({ ...(record.payload || {}) }),
          });
          records.push(event);
          if (records.length > capacity) {
            records.shift();
            dropped++;
          }
        }
        function beginStep(representedAt) {
          if (mode === "off") return;
          inputRevision = revision;
          append({ eventType: "trace-only:step-start", representedAt, phase: "clock-and-restart" }, "T2");
        }
        function stage(phase, representedAt) {
          append({ eventType: "trace-only:phase", representedAt, phase }, "T2");
        }
        function endStep(representedAt) {
          if (mode === "off") return;
          revision++;
          append({ eventType: "trace-only:step-end", representedAt, phase: "recording" }, "T2");
        }
        function event(record) {
          append(record, "T0");
        }
        function configure(nextMode, nextTraceId = "g1-trace-0001") {
          if (!Object.hasOwn(rank, nextMode)) throw new TypeError("invalid G1 observation level");
          mode = nextMode;
          traceId = String(nextTraceId);
          sequence = 0;
          revision = 0;
          inputRevision = 0;
          dropped = 0;
          records = [];
        }
        function clear() {
          sequence = 0;
          dropped = 0;
          records = [];
        }
        function snapshot() {
          return Object.freeze({
            schema: "g1-causal-trace-v1",
            level: mode,
            trace_id: traceId,
            revision,
            capacity,
            dropped,
            records: Object.freeze(records.map(record => Object.freeze({ ...record }))),
          });
        }
        return Object.freeze({
          version: "1.0.0",
          configure,
          clear,
          snapshot,
          level: () => mode,
          beginStep,
          stage,
          endStep,
          event,
        });
      }
      const G1Audit = createG1Observability();
      const F = [
        [0.035, 0.5, "GK"],
        [0.18, 0.14, "DF"],
        [0.16, 0.38, "DF"],
        [0.16, 0.62, "DF"],
        [0.18, 0.86, "DF"],
        [0.39, 0.16, "MF"],
        [0.35, 0.38, "MF"],
        [0.35, 0.62, "MF"],
        [0.39, 0.84, "MF"],
        [0.62, 0.36, "FW"],
        [0.62, 0.64, "FW"],
      ];

      function regulationPlayed() {
        return (G.period - 1) * C.half + Math.min(G.periodElapsed, C.half);
      }

      function startSecondHalf() {
        G.period = 2;
        G.periodElapsed = 0;
        G.lostTime = 0;
        G.addedTimeTarget = null;
        G.addedTimeAnnounced = false;
        kickoff(1);
        G.msg = "後半 キックオフ準備";
        G1Audit.event({
          eventType: "second-half-started",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          payload: { period: 2 },
        });
      }

      function endPeriod() {
        G1Audit.event({
          eventType: "period-ended",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          payload: { period: G.period },
        });
        if (G.period === 1) {
          G.state = "halftime";
          G.delay = 0;
          G.run = false;
          G.pause = true;
          G.restartTaker = null;
          G.msg = "ハーフタイム";
          for (const p of G.teams.flat()) {
            p.vx = p.vy = p.ax = p.ay = 0;
            p.kickAction = null;
          }
          ball.vx = ball.vy = ball.vz = 0;
        } else if (G.clockTest) {
          G.run = false;
          G.pause = true;
          G.state = "clock-test-finished";
          G.msg = "時間テスト終了";
          G.restartTaker = null;
          // No season result: no complete match was simulated.
        } else finishManualMatch();
      }

      function updatePeriodClock(dt, wasLive, clockRunning = true) {
        if (clockRunning) G.periodElapsed = Math.round((G.periodElapsed + dt) * 1e9) / 1e9;
        if (!wasLive) G.lostTime = Math.round((G.lostTime + dt) * 1e9) / 1e9;
        G.time = Math.max(0, C.match - regulationPlayed());
        if (G.periodElapsed >= C.half && G.addedTimeTarget === null) {
          G.addedTimeTarget = Math.ceil(G.lostTime / 60) * 60;
          G.addedTimeAnnounced = true;
          G.msg =
            (G.period === 1 ? "前半" : "後半") +
            " アディショナルタイム +" +
            Math.round(G.addedTimeTarget / 60) +
            "分";
        }
        if (G.addedTimeTarget !== null) {
          const increased = Math.ceil(G.lostTime / 60) * 60;
          G.addedTimeTarget = Math.max(G.addedTimeTarget, increased);
          if (G.periodElapsed >= C.half + G.addedTimeTarget) endPeriod();
        }
      }

      function spaceOpponents(team, x, y, min, kind) {
        for (const p of G.teams[1 - team]) {
          if (kind === "goal-kick" && inPen(team, p.x, p.y))
            p.x = defendsLeft(team) ? C.penX + 8 : C.W - C.penX - 8;
          const dx = p.x - x,
            dy = p.y - y,
            len = Math.hypot(dx, dy);
          if (len < min) {
            const a = len > 0.1 ? Math.atan2(dy, dx) : defendsLeft(team) ? 0 : Math.PI;
            p.x = clamp(x + Math.cos(a) * min, 4, 1046);
            p.y = clamp(y + Math.sin(a) * min, 4, 676);
          }
        }
      }

      function kickoff(t = 0) {
        for (const team of G.teams)
          for (const p of team) {
            const f = F[p.lineupSlot];
            const leftStart = defendsLeft(p.team),
              base = (p.team ? 1 - f[0] : f[0]) * C.W;
            p.x = G.period === 1 ? base : C.W - base;
            p.x = leftStart ? Math.min(521, p.x) : Math.max(529, p.x);
            p.y = f[1] * C.H;
            p.body = leftStart ? 0 : Math.PI;
            p.gazeAngle = p.body;
            p.vx = p.vy = p.ax = p.ay = 0;
            p.restartExempt = null;
            p.kickAction = null;
            p.protected = false;
            p.gkGrip = null;
            p.keeperReachTarget = null;
            p.catchHand = null;
            updateSkeleton(p, 0);
          }
        const taker = G.teams[t][9];
        taker.x = 525 - attackDirection(t) * 4;
        taker.y = 340;
        taker.restartExempt = "kickoff";
        updateSkeleton(taker, 0);
        spaceOpponents(t, 525, 340, 91.5, "kickoff");
        for (const p of G.teams.flat()) updateSkeleton(p, 0);
        Object.assign(ball, {
          x: 525,
          y: 340,
          z: 0,
          vx: 0,
          vy: 0,
          vz: 0,
          spinX: 0,
          spinZ: 0,
          previousPosition: { x: 525, y: 340, z: 0 },
          lastTeam: 1 - t,
          lastPlayer: null,
          lastMethod: "kickoff",
          deliberate: false,
          decisionPlayer: null,
          decisionTeam: null,
          decisionIntent: null,
          decisionContext: null,
          decisionExpectedDelta: 0,
          decisionStartValue: 0,
        });
        G.state = "kickoff";
        G.delay = 0.7;
        G.restartTaker = taker;
        G.nextKickoff = null;
        G.offside = null;
        G.msg = (t ? "RED" : "BLUE") + " キックオフ準備";
      }

      function offsideLine(team) {
        const xs = G.teams[1 - team].map((p) => p.x).sort((a, b) => a - b);
        return attackDirection(team) > 0
          ? Math.max(ball.x, xs[xs.length - 2])
          : Math.min(ball.x, xs[1]);
      }

      function isOffsidePosition(p) {
        if (attackDirection(p.team) > 0)
          return p.x > 525 && p.x > ball.x && p.x > offsideLine(p.team);
        return p.x < 525 && p.x < ball.x && p.x < offsideLine(p.team);
      }

      function markOffside(kicker, exempt) {
        G.offside = exempt
          ? null
          : {
              team: kicker.team,
              candidates: new Set(
                G.teams[kicker.team]
                  .filter((p) => p !== kicker && isOffsidePosition(p))
                  .map((p) => p.id),
              ),
            };
      }

      function seedRestartAwareness(p) {
        for (const q of G.teams.flat()) {
          if (q === p) continue;
          p.memory.set(q.id, {
            x: q.x,
            y: q.y,
            vx: q.vx,
            vy: q.vy,
            body: q.body,
            team: q.team,
            teamConfidence: 0.9,
            seen: G.senseTime,
            baseConfidence: 0.86,
            confidence: 0.86,
            zone: "core",
            level: "tracked",
          });
        }
      }

      function restartPassChoice(p, kind) {
        const dir = attackDirection(p.team),
          maxDistance = kind === "throw" ? 330 : kind === "kickoff" ? 260 : 470,
          minDistance = kind === "throw" ? 45 : 28,
          candidates = G.teams[p.team]
            .filter((q) => q !== p)
            .map((q) => {
              const distance = d(p, q),
                aim = { x: q.x + q.vx * 0.2, y: q.y + q.vy * 0.2 },
                nearestOpponent = Math.min(
                  ...G.teams[1 - p.team].map((o) => d(o, q)),
                ),
                openness = clamp(nearestOpponent / 75, 0, 1),
                progress = clamp((dir * (q.x - p.x)) / 220, -1, 1),
                preferredDistance = kind === "throw" ? 135 : 95,
                distanceFit = 1 - Math.min(1, Math.abs(distance - preferredDistance) / maxDistance),
                risk = laneRisk(p, aim),
                utility =
                  openness * 0.34 +
                  distanceFit * 0.34 +
                  progress * (kind === "corner" ? 0.3 : 0.12) -
                  risk * 0.42;
              return { q, aim, distance, utility, risk };
            })
            .filter((choice) => choice.distance >= minDistance && choice.distance <= maxDistance)
            .sort((a, b) => b.utility - a.utility);
        const best = candidates[0];
        if (best)
          return {
            action: "kick",
            intent: "pass",
            aim: best.aim,
            utility: best.utility,
            receiver: best.q.id,
          };
        return {
          action: "kick",
          intent: kind === "goal-kick" ? "clear" : "other",
          aim: chooseKickAim(p, kind === "goal-kick" ? "clear" : "other"),
          utility: 0,
          receiver: null,
        };
      }

      function prepareIFK(team, x, y, message) {
        resolveKickStop();
        Object.assign(ball, {
          x: clamp(x, 5, 1045),
          y: clamp(y, 5, 675),
          z: 0,
          vx: 0,
          vy: 0,
          vz: 0,
          spinX: 0,
          spinZ: 0,
          lastTeam: 1 - team,
          lastMethod: "ifk",
          deliberate: false,
        });
        G.offside = null;
        G.state = "ifk";
        G.delay = 0.8;
        G.msg = message;
        const p = G.teams[team]
          .filter((q) => q.role !== "GK")
          .reduce((a, q) => (d(q, ball) < d(a, ball) ? q : a));
        p.x = ball.x;
        p.y = ball.y;
        p.vx = p.vy = 0;
        p.restartExempt = "ifk";
        spaceOpponents(team, ball.x, ball.y, 91.5, "ifk");
        G.restartTaker = p;
      }

      function indirect(t, x, y) {
        let spotX = x;
        if (y >= 248.4 && y <= 431.6) {
          if (t === 0 && x < 55) spotX = 55;
          if (t === 1 && x > 995) spotX = 995;
        }
        prepareIFK(1 - t, spotX, y, "バックパス：間接FK");
      }

      function offsideOffence(p) {
        p.match.offsides++;
        G1Audit.event({
          eventType: "offside-offence",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          primaryEntityId: p.id,
          payload: { team: p.team, x: p.x, y: p.y },
        });
        prepareIFK(1 - p.team, p.x, p.y, "オフサイド：間接FK");
      }

      function interferesOffside(p) {
        if (
          !G.offside ||
          G.offside.team !== p.team ||
          !G.offside.candidates.has(p.id) ||
          d(p, ball) > 14
        )
          return false;
        return G.teams[1 - p.team].some((q) => d(q, ball) < 16);
      }

      function restart(kind, t, x, y) {
        resolveKickStop();
        for (const p of G.teams.flat()) {
          p.gkGrip = null;
          p.protected = false;
          p.keeperReachTarget = null;
        }
        Object.assign(ball, {
          x,
          y,
          z: 0,
          vx: 0,
          vy: 0,
          vz: 0,
          spinX: 0,
          spinZ: 0,
          previousPosition: { x, y, z: 0 },
          lastTeam: 1 - t,
          lastPlayer: null,
          lastMethod: kind,
          deliberate: false,
          decisionPlayer: null,
          decisionTeam: null,
          decisionIntent: null,
          decisionContext: null,
          decisionExpectedDelta: 0,
          decisionStartValue: 0,
        });
        G.offside = null;
        G.state = kind;
        G.delay = 0.6;
        G.msg =
          kind === "throw"
            ? "スローイン"
            : kind === "corner"
              ? "コーナーキック"
              : "ゴールキック";
        const pool = G.teams[t].filter((p) =>
            kind === "goal-kick" ? p.role === "GK" : p.role !== "GK",
          ),
          p = pool.reduce((a, q) => (d(q, ball) < d(a, ball) ? q : a));
        p.x = clamp(x, 4, 1046);
        p.y = clamp(y, 4, 676);
        p.vx = p.vy = 0;
        p.restartExempt = kind;
        spaceOpponents(t, x, y, kind === "throw" ? 20 : 91.5, kind);
        G.restartTaker = p;
        G1Audit.event({
          eventType: "restart-ordered",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          primaryEntityId: p.id,
          secondaryEntityId: "ball",
          payload: { kind, team: t, x, y },
        });
      }

      function goal(t) {
        if (G.state === "celebration") return;
        G.score[t]++;
        resolveKickStop(t);
        G.matchStats?.events.push((t ? "RED" : "BLUE") + "得点");
        G.msg = (t ? "RED" : "BLUE") + " GOAL!";
        G.state = "celebration";
        G.delay = 1;
        G.nextKickoff = 1 - t;
        G.offside = null;
        G.restartTaker = null;
        G.celebration = {
          team: t,
          scorer:
            ball.lastPlayer?.team === t
              ? ball.lastPlayer
              : G.teams[t].reduce((a, p) => (d(p, ball) < d(a, ball) ? p : a)),
        };
        clearKickDecision();
        ball.vx = ball.vy = ball.vz = ball.spinX = ball.spinZ = 0;
        for (const p of G.teams.flat()) {
          p.ax = p.ay = 0;
          p.kickAction = null;
          p.celebrating = p.team === t ? "join" : "reset";
        }
        G1Audit.event({
          eventType: "goal",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          primaryEntityId: G.celebration.scorer?.id ?? null,
          payload: { team: t, blue: G.score[0], red: G.score[1] },
        });
      }

      function advanceRestart() {
        if (G.delay > 0) return;
        if (G.state === "halftime") {
          startSecondHalf();
          return;
        }
        if (G.state === "celebration" && G.nextKickoff !== null) {
          G.celebration = null;
          kickoff(G.nextKickoff);
          return;
        }
        if (
          ["kickoff", "throw", "goal-kick", "corner", "ifk"].includes(
            G.state,
          ) &&
          G.restartTaker
        ) {
          const p = G.restartTaker,
            kind = G.state;
          seedRestartAwareness(p);
          const choice = restartPassChoice(p, kind);
          G.restartTaker = null;
          G.state = "live";
          G.msg = "プレー再開";
          kind === "throw" ? throwIn(p, choice) : kick(p, choice);
          G1Audit.event({
            eventType: "restart-live",
            representedAt: G.senseTime,
            phase: "clock-and-restart",
            primaryEntityId: p.id,
            payload: { kind },
          });
        }
      }

      function manualStats() {
        const stats = {};
        for (const p of G.teams.flat()) stats[p.id] = { ...p.match };
        return stats;
      }

      function finishManualMatch() {
        if (G.clockTest) throw new Error("Clock rehearsal cannot produce an official match result");
        if (G.matchRecorded) return;
        if (!seasonMatch || G.period !== 2) throw new Error("No prepared second-half match to finalize");
        // Future cognition/learning module must settle and update experience before finalization.
        // This foundation never invents ability gains, weight loss or injury results.
        const result = copySeasonData({
          schema: SEASON_RESULT_SCHEMA,
          matchId: seasonMatch.matchId,
          resultId: seasonMatch.matchId + ":final",
          status: "finished",
          teams: seasonMatch.teams.map((t, i) => ({ teamId: t.teamId, score: G.score[i] })),
          players: G.teams.flat().map(seasonPlayerSnapshot),
          events: G.matchStats?.events || [],
          modeledChanges: ["stamina", "fatigue", "stress", "lactateIndex", "limbFatigue"],
          notModeled: ["bodyMassChange", "longTermAbilityGrowth", "injury", "experienceTraining", "playingTime"],
        });
        seasonResult = result;
        G.matchRecorded = true;
        G.run = false;
        G.state = "finished";
        G.msg = "試合終了";
        G1Audit.event({
          eventType: "match-finished",
          representedAt: G.senseTime,
          phase: "rules-and-period",
          payload: { blue: G.score[0], red: G.score[1] },
        });
      }

      function clearKickDecision() {
        ball.decisionPlayer = null;
        ball.decisionTeam = null;
        ball.decisionIntent = null;
        ball.decisionContext = null;
        ball.decisionExpectedDelta = 0;
        ball.decisionStartValue = 0;
      }

      function resolveKickControl(receiver) {
        const kicker = ball.decisionPlayer;
        if (!kicker) return;
        const retained = receiver.team === ball.decisionTeam,
          dir = ball.decisionTeam ? -1 : 1,
          progress = dir * (receiver.x - ball.decisionX),
          intent = ball.decisionIntent,
          actualDelta =
            teamStateValue(ball.decisionTeam, receiver, receiver.x) -
            ball.decisionStartValue;
        if (retained) {
          kicker.match.kickRetained++;
          kicker.match.forwardGain += Math.max(0, progress);
        }
        if (intent)
          recordIntentPrediction(
            kicker,
            intent,
            ball.decisionContext,
            ball.decisionExpectedDelta,
            actualDelta,
            intent === "pass"
              ? retained
              : intent === "clear"
                ? progress >= 90
                : intent === "other"
                  ? retained
                  : false,
          );
        clearKickDecision();
      }

      function resolveKickStop(goalTeam = null) {
        const kicker = ball.decisionPlayer;
        if (!kicker) return;
        const intent = ball.decisionIntent,
          dir = ball.decisionTeam ? -1 : 1,
          progress = dir * (ball.x - ball.decisionX),
          actualDelta =
            teamStateValue(ball.decisionTeam, null, ball.x) -
            ball.decisionStartValue;
        if (intent)
          recordIntentPrediction(
            kicker,
            intent,
            ball.decisionContext,
            ball.decisionExpectedDelta,
            actualDelta,
            intent === "shoot"
              ? goalTeam === ball.decisionTeam
              : intent === "clear" && progress >= 90,
          );
        clearKickDecision();
      }
      // Fixed-step scheduling; no wall time is supplied to physical or player models.
      // Future full simulation plugs into this same scheduler; current driver is a rehearsal only.
      const CLOCK_STEP_S = 0.05, CLOCK_SPEEDS = [1, 2, 4, 8, 16, 32, 64];
      function createFixedStepClock(step, canRun) {
        let last = null, debt = 0, speed = 1;
        return {
          reset() { last = null; debt = 0; speed = 1; },
          suspend() { last = null; },
          setSpeed(next) {
            if (!CLOCK_SPEEDS.includes(next)) throw new RangeError("Unsupported clock speed");
            speed = next; last = null;
          },
          frame(now) {
            if (!Number.isFinite(now)) throw new TypeError("Invalid frame timestamp");
            if (!canRun()) { last = null; return 0; }
            if (last === null) { last = now; return 0; }
            // Keep the latest accepted timestamp when a stale frame arrives.
            if (now <= last) return 0;
            const elapsed = Math.min((now - last) / 1000, 0.25);
            last = now;
            // Bound work per frame; under overload the simulation slows, not the integration step.
            debt = Math.min(debt + elapsed * speed, CLOCK_STEP_S * 128);
            let count = 0;
            while (debt + 1e-10 >= CLOCK_STEP_S && count < 128 && canRun()) {
              debt = Math.max(0, debt - CLOCK_STEP_S);
              step(CLOCK_STEP_S);
              count++;
            }
            if (!canRun()) { last = null; debt = 0; }
            return count;
          },
        };
      }
      function clockTestStep(dt) {
        if (!G.clockTest || !G.run || G.pause || G.state === "halftime" || G.state === "clock-test-finished") return;
        G1Audit.beginStep(G.senseTime);
        G.senseTime = Math.round((G.senseTime + dt) * 1e9) / 1e9;
        // AI, player movement, fatigue and restart decisions are not yet connected.
        // Only integrate existing ball physics (no rule outcomes), then the regulation clock.
        updateBall(dt, false);
        G1Audit.stage("ball-physics", G.senseTime);
        updatePeriodClock(dt, true);
        G1Audit.stage("rules-and-period", G.senseTime);
        G1Audit.endStep(G.senseTime);
      }
      const matchClock = createFixedStepClock(clockTestStep, () => Boolean(G.run && !G.pause && G.clockTest));
      function startClockTest() {
        if (!seasonMatch || seasonResult || G.run || G.state === "clock-test-finished") return false;
        if (G.state === "halftime") startSecondHalf();
        else if (G.clockTest) return false;
        G.clockTest = true; G.run = true; G.pause = false;
        matchClock.suspend();
        return true;
      }
      function pauseClockTest() {
        if (!G.run || !G.clockTest) return false;
        G.pause = true; matchClock.suspend(); return true;
      }
      function resumeClockTest() {
        if (!G.run || !G.clockTest || !G.pause || G.state === "halftime" || G.state === "clock-test-finished") return false;
        G.pause = false; matchClock.suspend(); return true;
      }
      function setClockSpeed(speed) { matchClock.setSpeed(speed); G.speed = speed; }
      // Internal API only. Official match simulation and WorldOS result transport are later work.
      globalThis.WorldOSFootballEngine = Object.freeze({
        apiVersion: 1,
        engineVersion: "0.7.1",
        getView() {
          return {
            ready: Boolean(seasonMatch),
            finished: Boolean(seasonResult),
            halfSeconds: C.half,
            clock: {run:G.run, pause:G.pause, speed:G.speed, state:G.state, clockTest:Boolean(G.clockTest), period:G.period, periodElapsed:G.periodElapsed, score:[...G.score]},
            players: G.teams.flat().map(p => ({id:p.id,team:p.team,no:p.no,role:p.role,x:p.x,y:p.y,z:p.z})),
            ball: {x:ball.x,y:ball.y,z:ball.z},
          };
        },
        start: startClockTest,
        pause: pauseClockTest,
        resume: resumeClockTest,
        setSpeed: setClockSpeed,
        suspend: () => matchClock.suspend(),
        frame: now => matchClock.frame(now),
        inputSchema: SEASON_MATCH_SCHEMA,
        resultSchema: SEASON_RESULT_SCHEMA,
        prepareMatch(input) {
          const prepared = prepareSeasonMatch(input);
          G.clockTest = false; G.speed = 1; matchClock.reset();
          return prepared;
        },
        getMatchResult: getSeasonMatchResult,
      });
    
})();
