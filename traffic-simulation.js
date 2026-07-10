// 长椿路-冬青街交叉口交通仿真系统
// 基于郑州中原区实地勘测数据
class TrafficSimulation {
    constructor() {
        this.scene = null;
        this.camera = null;
        this.renderer = null;
        this.vehicles = [];
        this.bikes = [];
        this.pedestrians = [];
        this.trafficLights = [];
        this.lanes = [];
        this.parkedCars = [];
        this.isRunning = false;
        this.simulationTime = 0;
        this.speed = 1;
        this.lastTime = 0;
        this.autoRotate = false;

        // 方案II改善后道路横断面数据（单位：米）
        // 长椿路（主干道）：每方向 1左转+1直行+1直右混行 = 3车道，车道宽3.75m
        // 冬青街东进口：1直左+1直右 = 2车道，车道宽3.75m
        // 冬青街西进口：1条直左右三向车道，车道宽3.75m，展宽段50m+渐变段30m
        this.ROAD_CONFIG = {
            // 长椿路（主干道）- 改善后
            changchun: {
                motorLaneWidth: 3.75,     // 改善后车道宽度
                motorLanesPerDir: 3,      // 1左转+1直行+1直右混行
                bikeLaneWidth: 3.5,       // 改善后非机动车道（机非分隔带隔离）
                sidewalkWidth: 3.5,       // 改善后人行道
                centerMedianWidth: 6.5,   // 中央绿化分隔带（容纳安全岛）
                hasLeftTurnWaiting: true, // 设左转待转区(18m×3.75m)
                hasBikeAdvance: true      // 非机动车前置停止线
            },
            // 冬青街东进口 - 改善后
            dongqingEast: {
                motorLaneWidth: 3.75,
                motorLanesPerDir: 2,      // 1直左+1直右
                bikeLaneWidth: 2.5,       // 改善后非机动车道
                sidewalkWidth: 3.5,       // 改善后人行道
                centerMedianWidth: 4.0,   // 中央分隔带（容纳安全岛）
                hasLeftTurnWaiting: false,
                hasBikeAdvance: true
            },
            // 冬青街西进口 - 改善后（展宽设计）
            dongqingWest: {
                motorLaneWidth: 3.75,
                motorLanesPerDir: 1,      // 直左右三向车道
                bikeLaneWidth: 2.5,       // 改善后非机动车道（移除停车带）
                sidewalkWidth: 2.5,       // 西进口人行道
                centerMedianWidth: 4.0,
                wideningLength: 50,       // 展宽段长度
                transitionLength: 30,     // 渐变段长度
                hasParkingRemoved: true,  // 已移除占道停车
                hasBikeAdvance: true
            }
        };

        // 计算各道路半宽
        this.CHANGCHUN_HALF_WIDTH = (
            this.ROAD_CONFIG.changchun.sidewalkWidth +
            this.ROAD_CONFIG.changchun.bikeLaneWidth +
            this.ROAD_CONFIG.changchun.motorLaneWidth * this.ROAD_CONFIG.changchun.motorLanesPerDir +
            this.ROAD_CONFIG.changchun.centerMedianWidth / 2
        );
        this.DONGQING_EAST_HALF_WIDTH = (
            this.ROAD_CONFIG.dongqingEast.sidewalkWidth +
            this.ROAD_CONFIG.dongqingEast.bikeLaneWidth +
            this.ROAD_CONFIG.dongqingEast.motorLaneWidth * this.ROAD_CONFIG.dongqingEast.motorLanesPerDir +
            this.ROAD_CONFIG.dongqingEast.centerMedianWidth / 2
        );
        this.DONGQING_WEST_HALF_WIDTH = (
            this.ROAD_CONFIG.dongqingWest.sidewalkWidth +
            this.ROAD_CONFIG.dongqingWest.bikeLaneWidth +
            this.ROAD_CONFIG.dongqingWest.motorLaneWidth * this.ROAD_CONFIG.dongqingWest.motorLanesPerDir +
            this.ROAD_CONFIG.dongqingWest.centerMedianWidth / 2
        );

        // 方案II改善后信号配时（周期120秒，含非机动车早启早断）
        // 南北左转:绿灯20s; 南北直行:绿灯45s; 东西直行:绿灯45s
        // 非机动车早启3s（绿灯提前3s亮），早断2s（绿灯提前2s结束）
        this.SIGNAL_CONFIG = {
            cycle: 120,
            phases: [
                { name: 'Φ1 南北左转绿灯', duration: 20, type: 'green', group: 'ns-left' },
                { name: 'Φ1 南北左转黄灯', duration: 3, type: 'yellow', group: 'ns-left' },
                { name: 'Φ2 南北直行-非机动车早启', duration: 3, type: 'green', group: 'ns-bike-advance' },
                { name: 'Φ2 南北直行绿灯', duration: 40, type: 'green', group: 'ns-through' },
                { name: 'Φ2 南北直行黄灯', duration: 3, type: 'yellow', group: 'ns-through' },
                { name: 'Φ3 东西直行-非机动车早启', duration: 3, type: 'green', group: 'ew-bike-advance' },
                { name: 'Φ3 东西直行绿灯', duration: 38, type: 'green', group: 'ew-through' },
                { name: 'Φ3 东西直行黄灯', duration: 4, type: 'yellow', group: 'ew-through' }
            ]
        };

        // 真实高峰一小时流量数据（pcu/h）
        this.FLOW_DATA = {
            morningPeak: {
                north: { left: 152, through: 336, right: 104, total: 592 },
                south: { left: 84, through: 312, right: 56, total: 452 },
                west:  { left: 72, through: 156, right: 48, total: 276 },
                east:  { left: 80, through: 172, right: 72, total: 324 },
                grandTotal: 1644
            }
        };

        this.stats = {
            passed: 0, waiting: 0, total: 0,
            totalDelay: 0, maxQueue: 0, totalWaitTime: 0,
            startTime: 0, history: { delays: [], queues: [], throughputs: [] }
        };

        this.init();
        this.setupEventListeners();
        this.initCharts();
    }

    init() {
        const canvas = document.getElementById('simulation-canvas');
        const width = canvas.clientWidth;
        const height = canvas.clientHeight;

        this.scene = new THREE.Scene();
        this.scene.background = new THREE.Color(0x0a0a1a);
        this.scene.fog = new THREE.Fog(0x0a0a1a, 120, 280);

        this.camera = new THREE.PerspectiveCamera(55, width / height, 0.1, 1000);
        this.camera.position.set(70, 55, 70);
        this.camera.lookAt(0, 0, 0);

        this.renderer = new THREE.WebGLRenderer({ canvas: canvas, antialias: true });
        this.renderer.setSize(width, height);
        this.renderer.setPixelRatio(window.devicePixelRatio);
        this.renderer.shadowMap.enabled = true;
        this.renderer.shadowMap.type = THREE.PCFSoftShadowMap;

        this.createLights();
        this.createGround();
        this.createIntersection();
        this.createTrafficLights();
        this.createTrafficSigns();
        this.createBuildings();
        this.createParkedCars();

        this.animate();
    }

    createLights() {
        this.scene.add(new THREE.AmbientLight(0x404050, 0.5));
        const dirLight = new THREE.DirectionalLight(0xffffff, 0.8);
        dirLight.position.set(50, 70, 50);
        dirLight.castShadow = true;
        dirLight.shadow.mapSize.width = 2048;
        dirLight.shadow.mapSize.height = 2048;
        dirLight.shadow.camera.near = 0.5;
        dirLight.shadow.camera.far = 300;
        dirLight.shadow.camera.left = -120;
        dirLight.shadow.camera.right = 120;
        dirLight.shadow.camera.top = 120;
        dirLight.shadow.camera.bottom = -120;
        this.scene.add(dirLight);
    }

    createGround() {
        const ground = new THREE.Mesh(
            new THREE.PlaneGeometry(300, 300),
            new THREE.MeshStandardMaterial({ color: 0x1a1a2e, roughness: 0.8, metalness: 0.1 })
        );
        ground.rotation.x = -Math.PI / 2;
        ground.receiveShadow = true;
        this.scene.add(ground);

        this.scene.add(new THREE.GridHelper(300, 75, 0x2a2a4e, 0x1a1a3e));
    }

    // 构建长椿路-冬青街十字交叉口
    createIntersection() {
        const materials = {
            sidewalk: new THREE.MeshStandardMaterial({ color: 0x6a6a7a, roughness: 0.8 }),
            bikeLane: new THREE.MeshStandardMaterial({ color: 0x4a4a5a, roughness: 0.7, metalness: 0.2 }),
            motorLane: new THREE.MeshStandardMaterial({ color: 0x2a2a3a, roughness: 0.7, metalness: 0.2 }),
            centerMedian: new THREE.MeshStandardMaterial({ color: 0x2d5a27, roughness: 0.6 }),
            parkingLane: new THREE.MeshStandardMaterial({ color: 0x3a3a2a, roughness: 0.7 })
        };

        // 构建长椿路（南北向主干道）
        this.createChangchunRoad(materials);
        // 构建冬青街（东西向次干道）
        this.createDongqingRoad(materials);
        // 标线
        this.createRoadMarkings();
        // 人行横道（斑马线）
        this.createCrosswalks();
        // 左转待转区（长椿路）
        this.createLeftTurnWaitingAreas();
        // 安全岛（行人二次过街）
        this.createPedestrianRefugeIslands();
        // 车道定义
        this.createLanes();
    }

    // 长椿路（南北向主干道）：双向6车道
    createChangchunRoad(materials) {
        const cfg = this.ROAD_CONFIG.changchun;
        const halfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = cfg.sidewalkWidth, bl = cfg.bikeLaneWidth, ml = cfg.motorLaneWidth, cm = cfg.centerMedianWidth;
        const roadLength = 70;

        // 创建一个方向的道路分段（从中心向外侧）
        const createSide = (sign) => {
            // 人行道
            const sidewalk = new THREE.Mesh(
                new THREE.BoxGeometry(roadLength, 0.1, sw),
                materials.sidewalk
            );
            sidewalk.position.set(0, 0.05, sign * (halfW - sw / 2));
            sidewalk.receiveShadow = true;
            this.scene.add(sidewalk);

            // 非机动车道
            const bikeLane = new THREE.Mesh(
                new THREE.BoxGeometry(roadLength, 0.1, bl),
                materials.bikeLane
            );
            bikeLane.position.set(0, 0.05, sign * (halfW - sw - bl / 2));
            bikeLane.receiveShadow = true;
            this.scene.add(bikeLane);

            // 机动车道（3条：左转+直行+直行）
            for (let i = 0; i < cfg.motorLanesPerDir; i++) {
                const offset = sign * (halfW - sw - bl - ml / 2 - i * ml);
                const lane = new THREE.Mesh(
                    new THREE.BoxGeometry(roadLength, 0.1, ml),
                    materials.motorLane
                );
                lane.position.set(0, 0.05, offset);
                lane.receiveShadow = true;
                this.scene.add(lane);
            }
        };

        createSide(1);   // 东侧（南向行驶）
        createSide(-1);  // 西侧（北向行驶）

        // 中央分隔带
        const median = new THREE.Mesh(
            new THREE.BoxGeometry(roadLength, 0.15, cm),
            materials.centerMedian
        );
        median.position.set(0, 0.08, 0);
        median.receiveShadow = true;
        this.scene.add(median);
    }

    // 冬青街（东西向次干道）
    // 东进口：1左转+1直行；西进口：1直左混合车道+占道停车带
    createDongqingRoad(materials) {
        const cfgEast = this.ROAD_CONFIG.dongqingEast;
        const cfgWest = this.ROAD_CONFIG.dongqingWest;
        const halfWE = this.DONGQING_EAST_HALF_WIDTH;
        const halfWW = this.DONGQING_WEST_HALF_WIDTH;
        const sw = cfgEast.sidewalkWidth, bl = cfgEast.bikeLaneWidth, ml = cfgEast.motorLaneWidth, cm = cfgEast.centerMedianWidth;
        const roadLength = 50;

        // 东半部分（冬青街东进口：1左转+1直行）
        const createEastSide = (sign) => {
            const sidewalk = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, sw), materials.sidewalk);
            sidewalk.position.set(25 + roadLength / 2, 0.05, sign * (halfWE - sw / 2));
            sidewalk.receiveShadow = true;
            this.scene.add(sidewalk);

            const bikeLane = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, bl), materials.bikeLane);
            bikeLane.position.set(25 + roadLength / 2, 0.05, sign * (halfWE - sw - bl / 2));
            bikeLane.receiveShadow = true;
            this.scene.add(bikeLane);

            for (let i = 0; i < cfgEast.motorLanesPerDir; i++) {
                const offset = sign * (halfWE - sw - bl - ml / 2 - i * ml);
                const lane = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, ml), materials.motorLane);
                lane.position.set(25 + roadLength / 2, 0.05, offset);
                lane.receiveShadow = true;
                this.scene.add(lane);
            }
        };

        // 西半部分（冬青街西进口：1直左混合车道 + 占道停车带）
        const createWestSide = (sign) => {
            const sidewalk = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, sw), materials.sidewalk);
            sidewalk.position.set(-25 - roadLength / 2, 0.05, sign * (halfWW - sw / 2));
            sidewalk.receiveShadow = true;
            this.scene.add(sidewalk);

            // 非机动车道（被停车带侵占）
            const bikeLane = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, bl), materials.bikeLane);
            bikeLane.position.set(-25 - roadLength / 2, 0.05, sign * (halfWW - sw - bl / 2));
            bikeLane.receiveShadow = true;
            this.scene.add(bikeLane);

            // 占道停车带（仅在西进口设置，关键问题要素）
            if (sign === -1) {
                const parkingLane = new THREE.Mesh(
                    new THREE.BoxGeometry(roadLength, 0.1, cfgWest.parkingLaneWidth),
                    materials.parkingLane
                );
                parkingLane.position.set(-25 - roadLength / 2, 0.05, sign * (halfWW - sw - bl - cfgWest.parkingLaneWidth / 2));
                parkingLane.receiveShadow = true;
                this.scene.add(parkingLane);
            }

            // 直左混合车道（仅1条）
            for (let i = 0; i < cfgWest.motorLanesPerDir; i++) {
                const offset = sign * (halfWW - sw - bl - ml / 2 - i * ml - (sign === -1 ? cfgWest.parkingLaneWidth : 0));
                const lane = new THREE.Mesh(new THREE.BoxGeometry(roadLength, 0.1, ml), materials.motorLane);
                lane.position.set(-25 - roadLength / 2, 0.05, offset);
                lane.receiveShadow = true;
                this.scene.add(lane);
            }
        };

        createEastSide(1);
        createEastSide(-1);
        createWestSide(1);
        createWestSide(-1);

        // 中央分隔带
        const median = new THREE.Mesh(new THREE.BoxGeometry(100, 0.15, cm), materials.centerMedian);
        median.position.set(0, 0.08, 0);
        median.receiveShadow = true;
        this.scene.add(median);
    }

    createRoadMarkings() {
        const whiteMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.5 });
        const yellowMat = new THREE.MeshStandardMaterial({ color: 0xffff00, roughness: 0.5 });

        const cfg = this.ROAD_CONFIG.changchun;
        const halfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = cfg.sidewalkWidth, bl = cfg.bikeLaneWidth, ml = cfg.motorLaneWidth;

        // 行车道分界线（虚线：400mm长，200mm间隔 - 按图纸）
        const createDashedLine = (positions, offset, direction) => {
            positions.forEach(pos => {
                const dash = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, 0.2), whiteMat);
                if (direction === 'x') {
                    dash.position.set(pos, 0.12, offset);
                } else {
                    dash.position.set(offset, 0.12, pos);
                    dash.rotation.y = Math.PI / 2;
                }
                this.scene.add(dash);
            });
        };

        // 长椿路南北向虚线（每条车道间）
        for (let side = -1; side <= 1; side += 2) {
            for (let i = 0; i < cfg.motorLanesPerDir - 1; i++) {
                const offset = side * (halfW - sw - bl - ml * (i + 1));
                const positions = [];
                for (let z = -35; z < 35; z += 0.6) {
                    if (Math.abs(z) > 18 && Math.abs(z % 0.6) < 0.01) {
                        positions.push(z);
                    }
                }
                createDashedLine(positions, offset, 'z');
            }
        }

        // 长椿路中央双黄线（虚线，600mm长，400mm间隔）
        for (let z = -35; z < 35; z += 1) {
            if (Math.abs(z) > 18 && Math.abs(z % 1) < 0.01) {
                const yellow1 = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.2), yellowMat);
                yellow1.position.set(z, 0.12, 0.15);
                this.scene.add(yellow1);
                const yellow2 = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.2), yellowMat);
                yellow2.position.set(z, 0.12, -0.15);
                this.scene.add(yellow2);
            }
        }

        // 冬青街东进口虚线
        const cfgE = this.ROAD_CONFIG.dongqingEast;
        const halfWE = this.DONGQING_EAST_HALF_WIDTH;
        for (let side = -1; side <= 1; side += 2) {
            for (let i = 0; i < cfgE.motorLanesPerDir - 1; i++) {
                const offset = side * (halfWE - sw - bl - ml * (i + 1));
                const positions = [];
                for (let x = 25; x < 75; x += 0.6) {
                    if (Math.abs(x % 0.6) < 0.01) {
                        positions.push(x);
                    }
                }
                createDashedLine(positions, offset, 'x');
            }
        }

        // 冬青街中央双黄线
        for (let x = -70; x < 70; x += 1) {
            if (Math.abs(x) > 18 && Math.abs(x % 1) < 0.01) {
                const yellow1 = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.2), yellowMat);
                yellow1.position.set(x, 0.12, 0.15);
                yellow1.rotation.y = Math.PI / 2;
                this.scene.add(yellow1);
                const yellow2 = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.2), yellowMat);
                yellow2.position.set(x, 0.12, -0.15);
                yellow2.rotation.y = Math.PI / 2;
                this.scene.add(yellow2);
            }
        }

        // 导向箭头（按图纸尺寸）
        this.createDirectionArrows();

        // 停止线
        this.createStopLines();
    }

    // 创建导向箭头（直行/左转/右转/直左/直右）
    createDirectionArrows() {
        const whiteMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.5 });

        const createArrow = (x, z, rotY, type) => {
            const arrowGroup = new THREE.Group();

            // 箭头主体
            if (type === 'left') {
                const stem = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, 1.3), whiteMat);
                stem.position.set(0, 0, -0.25);
                arrowGroup.add(stem);

                const head = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.6), whiteMat);
                head.position.set(-0.35, 0, 0.45);
                head.rotation.z = -Math.PI / 4;
                arrowGroup.add(head);
            } else if (type === 'right') {
                const stem = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, 1.3), whiteMat);
                stem.position.set(0, 0, -0.25);
                arrowGroup.add(stem);

                const head = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.6), whiteMat);
                head.position.set(0.35, 0, 0.45);
                head.rotation.z = Math.PI / 4;
                arrowGroup.add(head);
            } else if (type === 'through') {
                const stem = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, 1.3), whiteMat);
                stem.position.set(0, 0, -0.25);
                arrowGroup.add(stem);

                const head = new THREE.Mesh(new THREE.BoxGeometry(0.6, 0.02, 0.6), whiteMat);
                head.position.set(0, 0, 0.6);
                head.rotation.z = Math.PI;
                arrowGroup.add(head);
            } else if (type === 'left-through') {
                const stem1 = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.02, 1.3), whiteMat);
                stem1.position.set(-0.15, 0, -0.25);
                arrowGroup.add(stem1);
                const head1 = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.02, 0.5), whiteMat);
                head1.position.set(-0.25, 0, 0.45);
                head1.rotation.z = -Math.PI / 4;
                arrowGroup.add(head1);

                const stem2 = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.02, 1.3), whiteMat);
                stem2.position.set(0.15, 0, -0.25);
                arrowGroup.add(stem2);
                const head2 = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.02, 0.5), whiteMat);
                head2.position.set(0.15, 0, 0.6);
                head2.rotation.z = Math.PI;
                arrowGroup.add(head2);
            } else if (type === 'through-right') {
                const stem1 = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.02, 1.3), whiteMat);
                stem1.position.set(-0.15, 0, -0.25);
                arrowGroup.add(stem1);
                const head1 = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.02, 0.5), whiteMat);
                head1.position.set(-0.15, 0, 0.6);
                head1.rotation.z = Math.PI;
                arrowGroup.add(head1);

                const stem2 = new THREE.Mesh(new THREE.BoxGeometry(0.3, 0.02, 1.3), whiteMat);
                stem2.position.set(0.15, 0, -0.25);
                arrowGroup.add(stem2);
                const head2 = new THREE.Mesh(new THREE.BoxGeometry(0.5, 0.02, 0.5), whiteMat);
                head2.position.set(0.25, 0, 0.45);
                head2.rotation.z = Math.PI / 4;
                arrowGroup.add(head2);
            }

            arrowGroup.position.set(x, 0.12, z);
            arrowGroup.rotation.y = rotY;
            this.scene.add(arrowGroup);
        };

        const cfg = this.ROAD_CONFIG.changchun;
        const halfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = cfg.sidewalkWidth, bl = cfg.bikeLaneWidth, ml = cfg.motorLaneWidth;
        const laneBase = halfW - sw - bl;

        // 长椿路南北进口导向箭头（距停止线4m和导向车道起点）
        // 南进口（从南向北行驶）
        createArrow(laneBase - ml / 2, 14, -Math.PI / 2, 'left');           // 左转车道
        createArrow(laneBase - ml * 1.5, 14, -Math.PI / 2, 'through');      // 直行车道
        createArrow(laneBase - ml * 2.5, 14, -Math.PI / 2, 'through-right'); // 直右车道

        // 北进口（从北向南行驶）
        createArrow(-(laneBase - ml / 2), -14, Math.PI / 2, 'left');
        createArrow(-(laneBase - ml * 1.5), -14, Math.PI / 2, 'through');
        createArrow(-(laneBase - ml * 2.5), -14, Math.PI / 2, 'through-right');

        // 冬青街东进口导向箭头
        const halfWE = this.DONGQING_EAST_HALF_WIDTH;
        const laneBaseE = halfWE - sw - bl;
        createArrow(14, laneBaseE - ml / 2, Math.PI, 'left-through');  // 直左车道
        createArrow(14, laneBaseE - ml * 1.5, Math.PI, 'through-right'); // 直右车道

        // 冬青街西进口导向箭头（直左右三向）
        const halfWW = this.DONGQING_WEST_HALF_WIDTH;
        const laneBaseW = halfWW - sw - bl;
        createArrow(-14, -(laneBaseW - ml / 2), 0, 'left-through');  // 直左车道

        // 远处第二组导向箭头
        createArrow(laneBase - ml / 2, 28, -Math.PI / 2, 'left');
        createArrow(laneBase - ml * 1.5, 28, -Math.PI / 2, 'through');
        createArrow(laneBase - ml * 2.5, 28, -Math.PI / 2, 'through-right');

        createArrow(-(laneBase - ml / 2), -28, Math.PI / 2, 'left');
        createArrow(-(laneBase - ml * 1.5), -28, Math.PI / 2, 'through');
        createArrow(-(laneBase - ml * 2.5), -28, Math.PI / 2, 'through-right');

        createArrow(28, laneBaseE - ml / 2, Math.PI, 'left-through');
        createArrow(28, laneBaseE - ml * 1.5, Math.PI, 'through-right');
    }

    createStopLines() {
        const whiteMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.5 });
        const ml = this.ROAD_CONFIG.changchun.motorLaneWidth;

        // 长椿路南北进口停止线
        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const ccMotorWidth = ml * 3;

        // 南进口停止线（z = 18）
        const southStop = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, ccMotorWidth), whiteMat);
        southStop.position.set(0, 0.12, 18 + ccHalfW - this.ROAD_CONFIG.changchun.sidewalkWidth - this.ROAD_CONFIG.changchun.bikeLaneWidth - ccMotorWidth / 2 - ml * 1.5);
        this.scene.add(southStop);

        // 北进口停止线（z = -18）
        const northStop = new THREE.Mesh(new THREE.BoxGeometry(0.4, 0.02, ccMotorWidth), whiteMat);
        northStop.position.set(0, 0.12, -(18 + ccHalfW - this.ROAD_CONFIG.changchun.sidewalkWidth - this.ROAD_CONFIG.changchun.bikeLaneWidth - ccMotorWidth / 2 - ml * 1.5));
        this.scene.add(northStop);

        // 冬青街东西进口停止线
        const dqStop1 = new THREE.Mesh(new THREE.BoxGeometry(ml * 2, 0.02, 0.4), whiteMat);
        dqStop1.position.set(18 + this.DONGQING_EAST_HALF_WIDTH - this.ROAD_CONFIG.dongqingEast.sidewalkWidth - this.ROAD_CONFIG.dongqingEast.bikeLaneWidth - ml, 0.12, 0);
        this.scene.add(dqStop1);

        const dqStop2 = new THREE.Mesh(new THREE.BoxGeometry(ml, 0.02, 0.4), whiteMat);
        dqStop2.position.set(-(18 + this.DONGQING_WEST_HALF_WIDTH - this.ROAD_CONFIG.dongqingWest.sidewalkWidth - this.ROAD_CONFIG.dongqingWest.bikeLaneWidth - ml / 2), 0.12, 0);
        this.scene.add(dqStop2);
    }

    createCrosswalks() {
        const whiteMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.5 });
        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const dqHalfWE = this.DONGQING_EAST_HALF_WIDTH;
        const dqHalfWW = this.DONGQING_WEST_HALF_WIDTH;

        // 南北方向过街斑马线（横跨冬青街）
        [1, -1].forEach(sign => {
            for (let i = 0; i < 8; i++) {
                const strip = new THREE.Mesh(
                    new THREE.BoxGeometry(0.6, 0.02, dqHalfWE * 2 - 1),
                    whiteMat
                );
                strip.position.set(sign * 21 + i * 0.8 * sign, 0.12, 0);
                this.scene.add(strip);
            }
        });

        // 东西方向过街斑马线（横跨长椿路）
        [1, -1].forEach(sign => {
            for (let i = 0; i < 8; i++) {
                const strip = new THREE.Mesh(
                    new THREE.BoxGeometry(ccHalfW * 2 - 1, 0.02, 0.6),
                    whiteMat
                );
                strip.position.set(0, 0.12, sign * 21 + i * 0.8 * sign);
                this.scene.add(strip);
            }
        });
    }

    // 长椿路左转待转区
    createLeftTurnWaitingAreas() {
        const yellowMat = new THREE.MeshStandardMaterial({ color: 0xffff00, roughness: 0.5 });
        const ml = this.ROAD_CONFIG.changchun.motorLaneWidth;
        const halfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = this.ROAD_CONFIG.changchun.sidewalkWidth, bl = this.ROAD_CONFIG.changchun.bikeLaneWidth;

        // 左转车道位置（最靠近中央分隔带）
        const leftLaneOffset = halfW - sw - bl - ml / 2;

        [1, -1].forEach(sign => {
            // 待转区虚线
            for (let i = 0; i < 5; i++) {
                const dash = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.02, 3), yellowMat);
                dash.position.set(sign * (5 + i * 3), 0.12, sign * leftLaneOffset);
                this.scene.add(dash);
            }
        });
    }

    // 行人二次过街安全岛
    createPedestrianRefugeIslands() {
        const islandMat = new THREE.MeshStandardMaterial({ color: 0x2d5a27, roughness: 0.6 });
        const cm = this.ROAD_CONFIG.changchun.centerMedianWidth;

        // 长椿路中央分隔带上的安全岛（东西向过街）
        [1, -1].forEach(sign => {
            const island = new THREE.Mesh(
                new THREE.BoxGeometry(4, 0.2, cm + 1),
                islandMat
            );
            island.position.set(0, 0.1, sign * 21);
            this.scene.add(island);
        });

        // 冬青街中央分隔带上的安全岛（南北向过街）
        [1, -1].forEach(sign => {
            const island = new THREE.Mesh(
                new THREE.BoxGeometry(cm + 1, 0.2, 4),
                islandMat
            );
            island.position.set(sign * 21, 0.1, 0);
            this.scene.add(island);
        });
    }

    // 车道定义（基于真实交叉口几何）
    createLanes() {
        this.lanes = [];
        const ml = this.ROAD_CONFIG.changchun.motorLaneWidth;
        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const dqHalfWE = this.DONGQING_EAST_HALF_WIDTH;
        const dqHalfWW = this.DONGQING_WEST_HALF_WIDTH;
        const sw = this.ROAD_CONFIG.changchun.sidewalkWidth;
        const bl = this.ROAD_CONFIG.changchun.bikeLaneWidth;
        const swE = this.ROAD_CONFIG.dongqingEast.sidewalkWidth;
        const blE = this.ROAD_CONFIG.dongqingEast.bikeLaneWidth;

        // 长椿路车道偏移基准（从中央分隔带向外）
        const ccLaneBase = ccHalfW - sw - bl;
        // 左转车道：ccLaneBase - ml/2
        // 直行车道1：ccLaneBase - ml*1.5
        // 直行车道2：ccLaneBase - ml*2.5

        const addLane = (road, role, direction, offset, startX, startZ, endX, endZ, stopPos, signalGroup) => {
            this.lanes.push({
                road, role, direction, offset,
                startPos: new THREE.Vector3(startX, 0, startZ),
                endPos: new THREE.Vector3(endX, 0, endZ),
                stopPos, signalGroup
            });
        };

        // === 长椿路北进口（车辆从北向南行驶，direction='south'）===
        // 左转车道（转向冬青街东）
        addLane('changchun-north', 'left', 'south', ccLaneBase - ml / 2,
            ccLaneBase - ml / 2, 50, -ml / 2, -50, 18, 'ns-left');
        // 直行车道1
        addLane('changchun-north', 'through', 'south', ccLaneBase - ml * 1.5,
            ccLaneBase - ml * 1.5, 50, ccLaneBase - ml * 1.5, -50, 18, 'ns-through');
        // 直行车道2
        addLane('changchun-north', 'through', 'south', ccLaneBase - ml * 2.5,
            ccLaneBase - ml * 2.5, 50, ccLaneBase - ml * 2.5, -50, 18, 'ns-through');
        // 右转车道（转向冬青街西，无信号控制）
        addLane('changchun-north', 'right', 'south', ccLaneBase - ml * 2.5,
            ccLaneBase - ml * 2.5, 50, -50, -(ccLaneBase - ml * 1.5), 18, 'free');

        // === 长椿路南进口（车辆从南向北行驶，direction='north'）===
        addLane('changchun-south', 'left', 'north', -(ccLaneBase - ml / 2),
            -(ccLaneBase - ml / 2), -50, ml / 2, 50, -18, 'ns-left');
        addLane('changchun-south', 'through', 'north', -(ccLaneBase - ml * 1.5),
            -(ccLaneBase - ml * 1.5), -50, -(ccLaneBase - ml * 1.5), 50, -18, 'ns-through');
        addLane('changchun-south', 'through', 'north', -(ccLaneBase - ml * 2.5),
            -(ccLaneBase - ml * 2.5), -50, -(ccLaneBase - ml * 2.5), 50, -18, 'ns-through');
        addLane('changchun-south', 'right', 'north', -(ccLaneBase - ml * 2.5),
            -(ccLaneBase - ml * 2.5), -50, 50, ccLaneBase - ml * 1.5, -18, 'free');

        // === 冬青街东进口（车辆从东向西行驶，direction='west'）===
        const dqELaneBase = dqHalfWE - swE - blE;
        // 左转车道（转向长椿路北）
        addLane('dongqing-east', 'left', 'west', dqELaneBase - ml / 2,
            50, dqELaneBase - ml / 2, -ml / 2, -50, 18, 'ew-through');  // 东西直行相位放行
        // 直行车道
        addLane('dongqing-east', 'through', 'west', dqELaneBase - ml * 1.5,
            50, dqELaneBase - ml * 1.5, dqELaneBase - ml * 1.5, -50, 18, 'ew-through');
        // 右转（无信号控制）
        addLane('dongqing-east', 'right', 'west', dqELaneBase - ml * 1.5,
            50, dqELaneBase - ml * 1.5, -50, -(dqELaneBase - ml / 2), 18, 'free');

        // === 冬青街西进口（车辆从西向东行驶，direction='east'）===
        // 直左混合车道（关键问题：左转阻挡直行）
        const dqWLaneBase = dqHalfWW - swE - blE - this.ROAD_CONFIG.dongqingWest.parkingLaneWidth;
        addLane('dongqing-west', 'through-left', 'east', -(dqWLaneBase - ml / 2),
            -50, -(dqWLaneBase - ml / 2), dqELaneBase - ml / 2, 50, -18, 'ew-through');
        // 右转（无信号控制）
        addLane('dongqing-west', 'right', 'east', -(dqWLaneBase - ml / 2),
            -50, -(dqWLaneBase - ml / 2), 50, dqELaneBase - ml / 2, -18, 'free');

        // 非机动车道
        this.createBikeLanes();
    }

    createBikeLanes() {
        this.bikeLanes = [];
        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = this.ROAD_CONFIG.changchun.sidewalkWidth;
        const bl = this.ROAD_CONFIG.changchun.bikeLaneWidth;
        const offset = ccHalfW - sw - bl / 2;

        this.bikeLanes.push({ direction: 'south', start: new THREE.Vector3(offset, 0, 50), end: new THREE.Vector3(offset, 0, -50) });
        this.bikeLanes.push({ direction: 'north', start: new THREE.Vector3(-offset, 0, -50), end: new THREE.Vector3(-offset, 0, 50) });
        this.bikeLanes.push({ direction: 'west', start: new THREE.Vector3(50, 0, offset), end: new THREE.Vector3(-50, 0, offset) });
        this.bikeLanes.push({ direction: 'east', start: new THREE.Vector3(-50, 0, -offset), end: new THREE.Vector3(50, 0, -offset) });

        // 创建非机动车前置停止线和待行区（方案II改善要素）
        this.createBikeAdvanceAreas();
    }

    // 非机动车前置停止线与待行区（方案II：前置2-3m，待行区5m×2.5m蓝色铺装）
    createBikeAdvanceAreas() {
        const blueMat = new THREE.MeshStandardMaterial({
            color: 0x1e40af, roughness: 0.6, metalness: 0.1,
            transparent: true, opacity: 0.7
        });
        const whiteLineMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.5 });

        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = this.ROAD_CONFIG.changchun.sidewalkWidth;
        const bl = this.ROAD_CONFIG.changchun.bikeLaneWidth;
        const bikeOffset = ccHalfW - sw - bl / 2;

        // 南北进口非机动车前置待行区（4个方向）
        const advanceAreas = [
            { x: bikeOffset, z: 16, rotY: 0 },      // 南进口
            { x: -bikeOffset, z: -16, rotY: 0 },     // 北进口
            { x: 16, z: bikeOffset, rotY: Math.PI / 2 },  // 东进口
            { x: -16, z: -bikeOffset, rotY: Math.PI / 2 } // 西进口
        ];

        advanceAreas.forEach(area => {
            // 蓝色彩色铺装待行区（5m×2.5m）
            const zone = new THREE.Mesh(
                new THREE.BoxGeometry(2.5, 0.08, 5),
                blueMat
            );
            zone.position.set(area.x, 0.09, area.z);
            zone.rotation.y = area.rotY;
            this.scene.add(zone);

            // 前置白色停止线（线宽10cm）
            const stopLine = new THREE.Mesh(
                new THREE.BoxGeometry(2.5, 0.02, 0.1),
                whiteLineMat
            );
            stopLine.position.set(
                area.x + (area.rotY === 0 ? 0 : 2.5),
                0.12,
                area.z + (area.rotY === 0 ? 2.5 : 0)
            );
            stopLine.rotation.y = area.rotY;
            this.scene.add(stopLine);
        });
    }

    // 创建交通标志（按图纸：指路标志、禁止停车、非机动车专用、左转待转区提示等）
    createTrafficSigns() {
        const poleMat = new THREE.MeshStandardMaterial({ color: 0x4a4a5a, roughness: 0.6 });
        const blueMat = new THREE.MeshStandardMaterial({ color: 0x1e40af, roughness: 0.6 });
        const redMat = new THREE.MeshStandardMaterial({ color: 0xef4444, roughness: 0.6 });
        const whiteMat = new THREE.MeshStandardMaterial({ color: 0xffffff, roughness: 0.8 });

        const cfg = this.ROAD_CONFIG.changchun;
        const halfW = this.CHANGCHUN_HALF_WIDTH;
        const sw = cfg.sidewalkWidth;

        // 创建标志杆和标志面板
        const createSign = (x, z, height, type, text, rotY = 0) => {
            const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.08, 0.12, height, 12), poleMat);
            pole.position.set(x, height / 2, z);
            this.scene.add(pole);

            let signGeom, signMat;
            if (type === 'direction') {
                signGeom = new THREE.BoxGeometry(2.0, 0.5, 0.05);
                signMat = blueMat;
            } else if (type === 'no-parking') {
                signGeom = new THREE.CylinderGeometry(0.3, 0.3, 0.05, 32);
                signMat = redMat;
            } else if (type === 'bike') {
                signGeom = new THREE.CylinderGeometry(0.3, 0.3, 0.05, 32);
                signMat = blueMat;
            } else {
                signGeom = new THREE.BoxGeometry(0.6, 0.6, 0.05);
                signMat = whiteMat;
            }

            const sign = new THREE.Mesh(signGeom, signMat);
            sign.position.set(x + 0.5 * Math.cos(rotY), height - 0.3, z + 0.5 * Math.sin(rotY));
            sign.rotation.y = rotY;
            this.scene.add(sign);

            if (type === 'no-parking') {
                const cross1 = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.04, 0.05), whiteMat);
                cross1.position.set(x + 0.5 * Math.cos(rotY), height - 0.3, z + 0.5 * Math.sin(rotY));
                cross1.rotation.y = rotY;
                this.scene.add(cross1);

                const cross2 = new THREE.Mesh(new THREE.BoxGeometry(0.2, 0.04, 0.05), whiteMat);
                cross2.position.set(x + 0.5 * Math.cos(rotY), height - 0.3, z + 0.5 * Math.sin(rotY));
                cross2.rotation.y = rotY;
                cross2.rotation.z = Math.PI / 2;
                this.scene.add(cross2);
            }

            if (type === 'bike') {
                const bikeFrame = new THREE.Mesh(new THREE.BoxGeometry(0.15, 0.03, 0.05), whiteMat);
                bikeFrame.position.set(x + 0.5 * Math.cos(rotY), height - 0.3, z + 0.5 * Math.sin(rotY));
                bikeFrame.rotation.y = rotY;
                this.scene.add(bikeFrame);
            }

            return { pole, sign };
        };

        // 长椿路指路标志（南北向）
        createSign(0, halfW + sw + 3, 5, 'direction', '长椿路', 0);
        createSign(0, -(halfW + sw + 3), 5, 'direction', '长椿路', 0);

        // 冬青街指路标志（东西向）
        createSign(halfW + sw + 3, 0, 5, 'direction', '冬青街', Math.PI / 2);
        createSign(-(halfW + sw + 3), 0, 5, 'direction', '冬青街', Math.PI / 2);

        // 禁止临时停车标志（按图纸，西进口附近）
        createSign(-30, -(halfW + sw + 2), 4, 'no-parking', '', Math.PI / 2);
        createSign(30, halfW + sw + 2, 4, 'no-parking', '', -Math.PI / 2);

        // 非机动车专用道标志
        createSign(0, halfW - sw / 2, 3, 'bike', '', 0);
        createSign(0, -(halfW - sw / 2), 3, 'bike', '', 0);
        createSign(halfW - sw / 2, 0, 3, 'bike', '', Math.PI / 2);
        createSign(-(halfW - sw / 2), 0, 3, 'bike', '', Math.PI / 2);

        // 左转待转区提示标志（长椿路南北进口）
        createSign(halfW + sw + 1, 30, 4, 'direction', '左转待转', -Math.PI / 2);
        createSign(-(halfW + sw + 1), -30, 4, 'direction', '左转待转', Math.PI / 2);
    }

    // 方案II已移除占道停车，此处仅保留方法占位
    createParkedCars() {
        // 方案II改善：已取消冬青街交叉口前后100m范围内路内停车带
        // 原停车带空间并入非机动车道，非机动车道宽度提升至2.5m
        this.parkedCars = [];
    }

    createTrafficLights() {
        const poleMat = new THREE.MeshStandardMaterial({ color: 0x4a4a5a, roughness: 0.6, metalness: 0.3 });

        const createLightHead = (x, z, rotationY, name) => {
            const pole = new THREE.Mesh(new THREE.CylinderGeometry(0.12, 0.18, 7, 16), poleMat);
            pole.position.set(x, 3.5, z);
            pole.castShadow = true;
            this.scene.add(pole);

            const box = new THREE.Mesh(
                new THREE.BoxGeometry(0.9, 2.2, 0.35),
                new THREE.MeshStandardMaterial({ color: 0x1a1a2a, roughness: 0.7 })
            );
            box.position.set(x + 0.6 * Math.cos(rotationY), 6, z + 0.6 * Math.sin(rotationY));
            box.rotation.y = rotationY;
            this.scene.add(box);

            const lightConfigs = [
                { y: 0.7, color: 0xef4444, name: 'red' },
                { y: 0, color: 0xeab308, name: 'yellow' },
                { y: -0.7, color: 0x22c55e, name: 'green' }
            ];

            const lights = {};
            lightConfigs.forEach(cfg => {
                // 灯外壳（黑色边框，更醒目）
                const housing = new THREE.Mesh(
                    new THREE.CylinderGeometry(0.32, 0.32, 0.15, 16),
                    new THREE.MeshStandardMaterial({ color: 0x0a0a0a, roughness: 0.8 })
                );
                housing.position.set(x + 0.6 * Math.cos(rotationY), 6 + cfg.y, z + 0.6 * Math.sin(rotationY));
                housing.rotation.x = Math.PI / 2;
                this.scene.add(housing);

                // 灯光本体（更大更亮）
                const light = new THREE.Mesh(
                    new THREE.SphereGeometry(0.25, 16, 16),
                    new THREE.MeshStandardMaterial({
                        color: 0x222222,
                        emissive: 0x000000,
                        emissiveIntensity: 0,
                        roughness: 0.3,
                        metalness: 0.5
                    })
                );
                light.position.set(x + 0.6 * Math.cos(rotationY), 6 + cfg.y, z + 0.6 * Math.sin(rotationY));
                light.userData = { color: cfg.color, isActive: false, name: name + '-' + cfg.name };
                this.scene.add(light);
                lights[cfg.name] = light;
            });

            this.trafficLights.push({ pole, box, lights, name });
        };

        const ccHalfW = this.CHANGCHUN_HALF_WIDTH;
        const dqHalfWE = this.DONGQING_EAST_HALF_WIDTH;
        const dqHalfWW = this.DONGQING_WEST_HALF_WIDTH;

        // 长椿路南北向信号灯（加大尺寸更醒目）
        createLightHead(ccHalfW - 2, 20, -Math.PI / 2, 'ns-south-left');
        createLightHead(ccHalfW - 5, 20, -Math.PI / 2, 'ns-south-through');
        createLightHead(-ccHalfW + 2, -20, Math.PI / 2, 'ns-north-left');
        createLightHead(-ccHalfW + 5, -20, Math.PI / 2, 'ns-north-through');

        // 冬青街东西向信号灯
        createLightHead(20, dqHalfWE - 2, Math.PI, 'ew-east');
        createLightHead(-20, -dqHalfWW + 2, 0, 'ew-west');

        // 人行道信号灯
        createLightHead(0, 22, 0, 'ped-ns');
        createLightHead(22, 0, -Math.PI / 2, 'ped-ew');
    }

    createBuildings() {
        const bldMat = new THREE.MeshStandardMaterial({ color: 0x2a2a4a, roughness: 0.7 });
        const winMat = new THREE.MeshStandardMaterial({ color: 0xffd700, emissive: 0xffd700, emissiveIntensity: 0.3, transparent: true, opacity: 0.8 });

        const createBuilding = (x, z, w, d, h) => {
            const b = new THREE.Mesh(new THREE.BoxGeometry(w, h, d), bldMat);
            b.position.set(x, h / 2, z);
            b.castShadow = true;
            b.receiveShadow = true;
            this.scene.add(b);

            // 窗户
            for (let i = 0; i < w; i += 2) {
                for (let j = 0; j < d; j += 2) {
                    for (let k = 1; k < h; k += 3) {
                        const win = new THREE.Mesh(new THREE.BoxGeometry(0.9, 1.4, 0.1), winMat);
                        win.position.set(x - w / 2 + i + 0.5, k + 0.7, z - d / 2 + j + 0.5);
                        this.scene.add(win);
                    }
                }
            }
        };

        const ccOff = this.CHANGCHUN_HALF_WIDTH + 4;
        const dqOff = this.DONGQING_EAST_HALF_WIDTH + 4;

        // 四角建筑
        createBuilding(-ccOff - 8, -dqOff - 8, 12, 10, 18);
        createBuilding(ccOff + 8, -dqOff - 8, 10, 12, 20);
        createBuilding(-ccOff - 8, dqOff + 8, 14, 10, 16);
        createBuilding(ccOff + 8, dqOff + 8, 12, 14, 22);
    }

    createVehicle(laneInfo) {
        const colors = [0xff4444, 0x4444ff, 0x44ff44, 0xffff44, 0xff44ff, 0x44ffff, 0xff8800, 0xffffff, 0x888888];
        const color = colors[Math.floor(Math.random() * colors.length)];

        const body = new THREE.Mesh(
            new THREE.BoxGeometry(4.5, 1.3, 1.9),
            new THREE.MeshStandardMaterial({ color, roughness: 0.5, metalness: 0.2 })
        );
        body.position.y = 0.85;

        const roof = new THREE.Mesh(
            new THREE.BoxGeometry(2.5, 0.9, 1.7),
            new THREE.MeshStandardMaterial({ color, roughness: 0.6 })
        );
        roof.position.y = 1.9;
        body.add(roof);

        const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1a1a1a, roughness: 0.8 });
        [[-1.8, 1], [1.8, 1], [-1.8, -1], [1.8, -1]].forEach(([x, z]) => {
            const wheel = new THREE.Mesh(new THREE.CylinderGeometry(0.3, 0.3, 0.4, 16), wheelMat);
            wheel.rotation.z = Math.PI / 2;
            wheel.position.set(x, 0.35, z * 1.05);
            body.add(wheel);
        });

        body.castShadow = true;

        let rotY;
        switch (laneInfo.direction) {
            case 'south': rotY = -Math.PI / 2; break;
            case 'north': rotY = Math.PI / 2; break;
            case 'west': rotY = 0; break;
            case 'east': rotY = Math.PI; break;
        }

        body.position.copy(laneInfo.startPos);
        body.rotation.y = rotY;
        this.scene.add(body);

        this.vehicles.push({
            mesh: body,
            lane: laneInfo,
            progress: 0,
            speed: 0,
            maxSpeed: 10 + Math.random() * 8,
            acceleration: 0.5,
            deceleration: 1.5,
            state: 'cruising',
            waitTime: 0
        });
    }

    createBike() {
        const lane = this.bikeLanes[Math.floor(Math.random() * this.bikeLanes.length)];
        const colors = [0xff6b6b, 0x4ecdc4, 0x45b7d1, 0xf9ca24, 0xa55eea, 0xff9ff3];
        const color = colors[Math.floor(Math.random() * colors.length)];

        const frame = new THREE.Mesh(
            new THREE.BoxGeometry(1.6, 0.2, 0.4),
            new THREE.MeshStandardMaterial({ color, roughness: 0.5 })
        );

        const wheelMat = new THREE.MeshStandardMaterial({ color: 0x1a1a1a });
        const frontWheel = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.25, 0.1, 16), wheelMat);
        frontWheel.rotation.z = Math.PI / 2;
        frontWheel.position.set(0.6, -0.35, 0);
        frame.add(frontWheel);

        const backWheel = new THREE.Mesh(new THREE.CylinderGeometry(0.25, 0.25, 0.1, 16), wheelMat);
        backWheel.rotation.z = Math.PI / 2;
        backWheel.position.set(-0.6, -0.35, 0);
        frame.add(backWheel);

        frame.castShadow = true;
        frame.position.copy(lane.start.clone());
        frame.position.y = 0.6;

        let rotY;
        switch (lane.direction) {
            case 'south': rotY = -Math.PI / 2; break;
            case 'north': rotY = Math.PI / 2; break;
            case 'west': rotY = 0; break;
            case 'east': rotY = Math.PI; break;
        }
        frame.rotation.y = rotY;
        this.scene.add(frame);

        this.bikes.push({ mesh: frame, lane, speed: 3 + Math.random() * 2, progress: 0 });
    }

    createPedestrian() {
        const positions = [
            { x: -this.CHANGCHUN_HALF_WIDTH - 1.5, z: 21, dir: 'north' },
            { x: this.CHANGCHUN_HALF_WIDTH + 1.5, z: -21, dir: 'south' },
            { x: 21, z: -this.DONGQING_EAST_HALF_WIDTH - 1.5, dir: 'east' },
            { x: -21, z: this.DONGQING_EAST_HALF_WIDTH + 1.5, dir: 'west' }
        ];
        const pos = positions[Math.floor(Math.random() * positions.length)];
        const colors = [0x3498db, 0xe74c3c, 0x2ecc71, 0xf39c12, 0x9b59b6];
        const color = colors[Math.floor(Math.random() * colors.length)];

        const body = new THREE.Mesh(
            new THREE.CapsuleGeometry(0.3, 1, 8, 16),
            new THREE.MeshStandardMaterial({ color })
        );
        body.position.set(pos.x, 0.8, pos.z);

        const head = new THREE.Mesh(
            new THREE.SphereGeometry(0.25, 16, 16),
            new THREE.MeshStandardMaterial({ color: 0xffcc99 })
        );
        head.position.y = 1.2;
        body.add(head);
        body.castShadow = true;

        let rotY;
        switch (pos.dir) {
            case 'north': rotY = Math.PI / 2; break;
            case 'south': rotY = -Math.PI / 2; break;
            case 'east': rotY = Math.PI; break;
            case 'west': rotY = 0; break;
        }
        body.rotation.y = rotY;
        this.scene.add(body);

        this.pedestrians.push({
            mesh: body,
            direction: pos.dir,
            speed: 1 + Math.random() * 0.5,
            startX: pos.x,
            startZ: pos.z,
            progress: 0
        });
    }

    // 按真实信号配时更新红绿灯
    updateTrafficLights() {
        const t = this.simulationTime % this.SIGNAL_CONFIG.cycle;
        const phases = this.SIGNAL_CONFIG.phases;

        let accumulated = 0;
        let currentPhaseIdx = 0;
        for (let i = 0; i < phases.length; i++) {
            accumulated += phases[i].duration;
            if (t < accumulated) {
                currentPhaseIdx = i;
                break;
            }
        }

        const currentPhase = phases[currentPhaseIdx];

        const setLightState = (lightName, state) => {
            const tl = this.trafficLights.find(t => t.name === lightName);
            if (!tl) return;

            // 关闭所有灯（仅保留微弱底色）
            Object.keys(tl.lights).forEach(key => {
                tl.lights[key].material.emissiveIntensity = 0;
                tl.lights[key].material.color.setHex(0x1a1a1a);
                tl.lights[key].userData.isActive = false;
            });

            // 点亮对应灯（高亮 + 高发光强度）
            const activeLight = state === 'red' ? tl.lights.red :
                                state === 'yellow' ? tl.lights.yellow :
                                tl.lights.green;
            activeLight.material.emissiveIntensity = 3.5;
            activeLight.material.color.setHex(activeLight.userData.color);
            activeLight.userData.isActive = true;
        };

        // 默认全部红灯
        this.trafficLights.forEach(tl => setLightState(tl.name, 'red'));

        // 根据当前相位激活对应信号灯
        if (currentPhase.group === 'ns-left') {
            setLightState('ns-south-left', currentPhase.type);
            setLightState('ns-north-left', currentPhase.type);
        } else if (currentPhase.group === 'ns-bike-advance') {
            // 非机动车早启3s：直行信号灯同步亮绿灯
            setLightState('ns-south-through', 'green');
            setLightState('ns-north-through', 'green');
        } else if (currentPhase.group === 'ns-through') {
            setLightState('ns-south-through', currentPhase.type);
            setLightState('ns-north-through', currentPhase.type);
        } else if (currentPhase.group === 'ew-bike-advance') {
            // 非机动车早启3s：东西直行信号灯同步亮绿灯
            setLightState('ew-east', 'green');
            setLightState('ew-west', 'green');
        } else if (currentPhase.group === 'ew-through') {
            setLightState('ew-east', currentPhase.type);
            setLightState('ew-west', currentPhase.type);
        }

        // 更新UI
        const phaseEl = document.getElementById('current-phase');
        if (phaseEl) phaseEl.textContent = currentPhase.name;

        const cycleEl = document.getElementById('cycle-time');
        if (cycleEl) cycleEl.textContent = `${Math.floor(t)}/${this.SIGNAL_CONFIG.cycle}s`;

        // 更新信号灯覆盖层
        this.updateLightOverlays(currentPhase);
    }

    updateLightOverlays(currentPhase) {
        const overlayMap = {
            'ns-left': ['ns-south-left', 'ns-north-left'],
            'ns-through': ['ns-south-through', 'ns-north-through'],
            'ew-through': ['ew-east', 'ew-west']
        };

        const lights = overlayMap[currentPhase.group] || [];
        lights.forEach(name => {
            const el = document.getElementById(`overlay-${name}`);
            if (el) {
                el.className = `light-indicator ${currentPhase.type}`;
            }
        });
    }

    getSignalState(signalGroup) {
        if (signalGroup === 'free') return 'green';  // 右转无信号控制

        const t = this.simulationTime % this.SIGNAL_CONFIG.cycle;
        const phases = this.SIGNAL_CONFIG.phases;

        let accumulated = 0;
        for (let i = 0; i < phases.length; i++) {
            accumulated += phases[i].duration;
            if (t < accumulated) {
                // 非机动车早启相位期间，对应方向的直行车辆也可视为绿灯
                if (phases[i].group === 'ns-bike-advance' && signalGroup === 'ns-through') return 'green';
                if (phases[i].group === 'ew-bike-advance' && signalGroup === 'ew-through') return 'green';
                if (phases[i].group === signalGroup) return phases[i].type;
                return 'red';
            }
        }
        return 'red';
    }

    // 按真实流量比例生成车辆
    spawnVehicles() {
        if (!this.isRunning) return;

        // 基于高峰流量数据生成车辆
        // 总流量1644 pcu/h，转换为每秒生成概率
        const totalFlowPerSec = 1644 / 3600; // ≈ 0.456 pcu/s
        const spawnRate = totalFlowPerSec * 0.5; // 缩放因子

        if (Math.random() < spawnRate * 0.1 && this.vehicles.length < 60) {
            // 按各进口流量比例随机选择
            const flow = this.FLOW_DATA.morningPeak;
            const totalFlow = flow.north.total + flow.south.total + flow.west.total + flow.east.total;
            const r = Math.random() * totalFlow;

            let approach, approachFlow;
            if (r < flow.north.total) { approach = 'north'; approachFlow = flow.north; }
            else if (r < flow.north.total + flow.south.total) { approach = 'south'; approachFlow = flow.south; }
            else if (r < flow.north.total + flow.south.total + flow.west.total) { approach = 'west'; approachFlow = flow.west; }
            else { approach = 'east'; approachFlow = flow.east; }

            // 按左/直/右比例选择车道
            const dirTotal = approachFlow.left + approachFlow.through + approachFlow.right;
            const r2 = Math.random() * dirTotal;
            let role;
            if (r2 < approachFlow.left) role = 'left';
            else if (r2 < approachFlow.left + approachFlow.through) role = 'through';
            else role = 'right';

            // 特殊处理：西进口是直左混合车道
            if (approach === 'west') {
                role = Math.random() < (approachFlow.left / (approachFlow.left + approachFlow.through + approachFlow.right)) ?
                    'through-left' : (Math.random() < 0.5 ? 'through-left' : 'right');
            }

            // 查找匹配车道
            const roadMap = {
                'north': 'changchun-north',
                'south': 'changchun-south',
                'east': 'dongqing-east',
                'west': 'dongqing-west'
            };
            const availableLanes = this.lanes.filter(l => l.road === roadMap[approach] && l.role === role);
            if (availableLanes.length > 0) {
                const lane = availableLanes[0];
                const hasVehicleAtStart = this.vehicles.some(v => v.lane === lane && v.progress < 0.15);
                if (!hasVehicleAtStart) this.createVehicle(lane);
            }
        }

        // 非机动车
        if (Math.random() < 0.02 && this.bikes.length < 20) this.createBike();
        // 行人
        if (Math.random() < 0.01 && this.pedestrians.length < 10) this.createPedestrian();
    }

    updateVehicles(deltaTime) {
        const dt = deltaTime * this.speed;
        this.simulationTime += dt;
        this.updateTrafficLights();
        this.spawnVehicles();

        this.vehicles.forEach((vehicle, index) => {
            const stopPos = vehicle.lane.stopPos;
            let currentPos;
            if (vehicle.lane.direction === 'south' || vehicle.lane.direction === 'north') {
                currentPos = vehicle.mesh.position.z;
            } else {
                currentPos = vehicle.mesh.position.x;
            }

            // 判断是否已经越过停止线
            const crossedStopLine = vehicle.lane.direction === 'south' ? (currentPos < stopPos) :
                vehicle.lane.direction === 'north' ? (currentPos > stopPos) :
                vehicle.lane.direction === 'west' ? (currentPos < stopPos) : (currentPos > stopPos);

            const distToStop = Math.abs(currentPos - stopPos);
            const signalState = this.getSignalState(vehicle.lane.signalGroup);

            // 严格信号灯控制：未过停止线 + 非绿灯 + 接近停止线 → 必须停车
            if (!crossedStopLine && signalState !== 'green' && distToStop < 15) {
                if (distToStop < 3) {
                    // 已到停止线前，强制停车
                    vehicle.speed = 0;
                    vehicle.state = 'waiting_signal';
                    vehicle.waitTime += dt;
                } else if (distToStop < 8) {
                    // 接近停止线，开始减速
                    vehicle.state = 'decelerating';
                    const targetSpeed = Math.max(0, (distToStop - 3) * 2);
                    vehicle.speed = Math.min(vehicle.speed, targetSpeed);
                } else {
                    // 远处开始减速
                    vehicle.state = 'decelerating';
                    if (vehicle.speed > 5) vehicle.speed = Math.max(5, vehicle.speed - vehicle.deceleration * dt * 2);
                }
            } else {
                vehicle.state = 'cruising';
                if (vehicle.speed < vehicle.maxSpeed) vehicle.speed += vehicle.acceleration * dt;

                // 前车检测（跟车避撞）
                const frontVehicle = this.vehicles.find(v => {
                    if (v === vehicle) return false;
                    if (v.lane.direction !== vehicle.lane.direction) return false;
                    if (Math.abs(v.lane.offset - vehicle.lane.offset) > 0.5) return false;

                    let vPos, vehPos;
                    if (vehicle.lane.direction === 'south' || vehicle.lane.direction === 'north') {
                        vPos = v.mesh.position.z;
                        vehPos = currentPos;
                    } else {
                        vPos = v.mesh.position.x;
                        vehPos = currentPos;
                    }

                    const isAhead = vehicle.lane.direction === 'south' ? (vPos < vehPos) :
                        vehicle.lane.direction === 'north' ? (vPos > vehPos) :
                        vehicle.lane.direction === 'west' ? (vPos < vehPos) : (vPos > vehPos);

                    return isAhead && Math.abs(vPos - vehPos) < 10;
                });

                if (frontVehicle) {
                    const gap = Math.abs(frontVehicle.mesh.position.x - vehicle.mesh.position.x) +
                                Math.abs(frontVehicle.mesh.position.z - vehicle.mesh.position.z);
                    if (gap < 6) {
                        vehicle.speed = Math.min(vehicle.speed, frontVehicle.speed * 0.8);
                    } else if (gap < 10) {
                        vehicle.speed = Math.min(vehicle.speed, frontVehicle.speed);
                    }
                }
            }

            vehicle.progress += vehicle.speed * dt * 0.015;

            const start = vehicle.lane.startPos;
            const end = vehicle.lane.endPos;
            let newPos = new THREE.Vector3().lerpVectors(start, end, vehicle.progress);

            // 左转曲线（二次贝塞尔曲线）
            if (vehicle.lane.role === 'left' || vehicle.lane.role === 'through-left') {
                const midOffset = new THREE.Vector3();
                if (vehicle.lane.direction === 'south') midOffset.set(-vehicle.lane.offset * 1.5, 0, 0);
                else if (vehicle.lane.direction === 'north') midOffset.set(vehicle.lane.offset * 1.5, 0, 0);
                else if (vehicle.lane.direction === 'west') midOffset.set(0, 0, vehicle.lane.offset * 1.5);
                else midOffset.set(0, 0, -vehicle.lane.offset * 1.5);

                const mid = new THREE.Vector3().lerpVectors(start, end, 0.5).add(midOffset);
                const q = Math.min(vehicle.progress, 1);
                
                // 二次贝塞尔曲线路径
                newPos.set(
                    (1 - q) * (1 - q) * start.x + 2 * (1 - q) * q * mid.x + q * q * end.x,
                    0,
                    (1 - q) * (1 - q) * start.z + 2 * (1 - q) * q * mid.z + q * q * end.z
                );

                // 计算切线方向：P'(t) = 2(1-t)(P1-P0) + 2t(P2-P1)
                const dx = 2 * (1 - q) * (mid.x - start.x) + 2 * q * (end.x - mid.x);
                const dz = 2 * (1 - q) * (mid.z - start.z) + 2 * q * (end.z - mid.z);
                // 车身朝向运动方向（车头朝前，rotation.y 是绕Y轴的角度，指向 -x 方向为 0）
                const targetRot = Math.atan2(dx, dz);
                vehicle.mesh.rotation.y = targetRot;
            }

            // 右转曲线（圆弧）
            if (vehicle.lane.role === 'right') {
                const turnRadius = 15;
                let turning = false;
                let angle = 0, cx = 0, cz = 0, startAngle = 0, rotDir = 1;
                
                if (vehicle.progress > 0.4 && vehicle.progress < 0.7) {
                    turning = true;
                    angle = (vehicle.progress - 0.4) / 0.3 * Math.PI / 2;
                    const dir = vehicle.lane.direction;
                    if (dir === 'south') { cx = 0; cz = 18; startAngle = -Math.PI; }
                    else if (dir === 'north') { cx = 0; cz = -18; startAngle = 0; }
                    else if (dir === 'west') { cx = 18; cz = 0; startAngle = Math.PI / 2; }
                    else { cx = -18; cz = 0; startAngle = -Math.PI / 2; }

                    rotDir = (dir === 'south' || dir === 'west') ? 1 : -1;
                    newPos.set(
                        cx + turnRadius * Math.cos(startAngle + rotDir * angle),
                        0,
                        cz + turnRadius * Math.sin(startAngle + rotDir * angle)
                    );
                }

                if (turning) {
                    // 圆弧切线方向 = 半径方向 + π/2（垂直于半径，沿运动方向）
                    const tangentAngle = startAngle + rotDir * angle + rotDir * Math.PI / 2;
                    // 转换为车身rotation.y（车身朝向 = atan2(dx, dz)）
                    const dx = turnRadius * (-Math.sin(startAngle + rotDir * angle)) * rotDir;
                    const dz = turnRadius * (Math.cos(startAngle + rotDir * angle)) * rotDir;
                    const targetRot = Math.atan2(dx, dz);
                    vehicle.mesh.rotation.y = targetRot;
                }
            }

            vehicle.mesh.position.copy(newPos);

            if (vehicle.progress >= 1) {
                this.scene.remove(vehicle.mesh);
                this.vehicles.splice(index, 1);
                this.stats.passed++;
            }
        });

        // 非机动车更新
        this.bikes.forEach((bike, index) => {
            bike.progress += bike.speed * dt * 0.015;
            const newPos = new THREE.Vector3().lerpVectors(bike.lane.start, bike.lane.end, bike.progress);
            newPos.y = 0.6;
            bike.mesh.position.copy(newPos);
            if (bike.progress >= 1) {
                this.scene.remove(bike.mesh);
                this.bikes.splice(index, 1);
            }
        });

        // 行人更新
        this.pedestrians.forEach((ped, index) => {
            ped.progress += ped.speed * dt * 0.01;
            let newX = ped.startX, newZ = ped.startZ;
            switch (ped.direction) {
                case 'north': newZ = ped.startZ + ped.progress * 80; break;
                case 'south': newZ = ped.startZ - ped.progress * 80; break;
                case 'east': newX = ped.startX + ped.progress * 80; break;
                case 'west': newX = ped.startX - ped.progress * 80; break;
            }
            ped.mesh.position.set(newX, 0.8, newZ);
            if (ped.progress >= 1) {
                this.scene.remove(ped.mesh);
                this.pedestrians.splice(index, 1);
            }
        });

        this.stats.waiting = this.vehicles.filter(v => v.state === 'waiting_signal' || v.state === 'decelerating').length;
        this.stats.total = this.vehicles.length;

        // 累积总延误
        this.vehicles.forEach(v => {
            if (v.state === 'waiting_signal' || v.state === 'decelerating') {
                this.stats.totalDelay += dt;
                this.stats.totalWaitTime += dt;
            }
        });

        // 最大排队长度
        if (this.stats.waiting > this.stats.maxQueue) {
            this.stats.maxQueue = this.stats.waiting;
        }

        // 每5秒记录一次历史数据
        if (Math.floor(this.simulationTime / 5) > this.stats.history.delays.length - 1) {
            this.stats.history.delays.push(this.stats.totalDelay.toFixed(1));
            this.stats.history.queues.push(this.stats.waiting);
            this.stats.history.throughputs.push(this.stats.passed);
            if (this.stats.history.delays.length > 24) {
                this.stats.history.delays.shift();
                this.stats.history.queues.shift();
                this.stats.history.throughputs.shift();
            }
        }

        this.updateStats();
    }

    // 生成仿真报告
    generateReport() {
        const duration = this.simulationTime;
        const avgDelay = this.stats.passed > 0 ? (this.stats.totalDelay / this.stats.passed).toFixed(2) : '0.00';
        const throughput = this.stats.passed > 0 ? (this.stats.passed / (duration / 60)).toFixed(1) : '0.0';
        const serviceLevel = this.getServiceLevel(parseFloat(avgDelay));

        const reportHtml = `
            <div class="report-section">
                <h4>仿真概况</h4>
                <div class="report-grid">
                    <div class="report-item"><span class="r-label">仿真时长</span><span class="r-value">${duration.toFixed(0)}秒 (${(duration/60).toFixed(1)}分钟)</span></div>
                    <div class="report-item"><span class="r-label">通过车辆总数</span><span class="r-value">${this.stats.passed} 辆</span></div>
                    <div class="report-item"><span class="r-label">当前车辆数</span><span class="r-value">${this.stats.total} 辆</span></div>
                    <div class="report-item"><span class="r-label">非机动车</span><span class="r-value">${this.bikes.length} 辆</span></div>
                    <div class="report-item"><span class="r-label">行人数</span><span class="r-value">${this.pedestrians.length} 人</span></div>
                </div>
            </div>
            <div class="report-section">
                <h4>运行效率指标</h4>
                <div class="report-grid">
                    <div class="report-item"><span class="r-label">平均延误</span><span class="r-value">${avgDelay} s/辆</span></div>
                    <div class="report-item"><span class="r-label">通行流量</span><span class="r-value">${throughput} 辆/分</span></div>
                    <div class="report-item"><span class="r-label">最大排队长度</span><span class="r-value">${this.stats.maxQueue} 辆</span></div>
                    <div class="report-item"><span class="r-label">当前排队</span><span class="r-value">${this.stats.waiting} 辆</span></div>
                    <div class="report-item"><span class="r-label">总延误时间</span><span class="r-value">${this.stats.totalDelay.toFixed(0)} 秒</span></div>
                </div>
            </div>
            <div class="report-section">
                <h4>服务水平评价</h4>
                <div class="service-level">
                    <div class="sl-grade ${serviceLevel.cls}">${serviceLevel.grade}</div>
                    <div class="sl-desc">
                        <div class="sl-name">${serviceLevel.name}</div>
                        <div class="sl-detail">${serviceLevel.desc}</div>
                    </div>
                </div>
            </div>
            <div class="report-section">
                <h4>改善效果对比（VISSIM基准）</h4>
                <table class="report-table">
                    <thead><tr><th>指标</th><th>方案I（现状）</th><th>方案II（改善）</th><th>改善率</th></tr></thead>
                    <tbody>
                        <tr><td>平均延误(s)</td><td>52.3</td><td>${avgDelay}</td><td class="improve">${((52.3 - parseFloat(avgDelay)) / 52.3 * 100).toFixed(1)}%</td></tr>
                        <tr><td>最大排队(辆)</td><td>28</td><td>${this.stats.maxQueue}</td><td class="improve">${((28 - this.stats.maxQueue) / 28 * 100).toFixed(1)}%</td></tr>
                        <tr><td>服务水平</td><td>E</td><td>${serviceLevel.grade}</td><td class="improve">↑</td></tr>
                    </tbody>
                </table>
            </div>
            <div class="report-section">
                <h4>结论与建议</h4>
                <div class="conclusion-box">
                    <p>本仿真基于长椿路-冬青街交叉口方案II改善设计（左转待转+车道调整+二次过街+安全岛），采用真实高峰流量数据（1644 pcu/h）。</p>
                    <p>方案II通过车道宽度统一3.75m、左转待转区、非机动车早启早断、行人二次过街安全岛等措施，有效降低了交叉口平均延误和排队长度。</p>
                    <p>AHP综合评价：方案II得分85.94分，远高于方案I（49.55分），确定为推荐实施方案。</p>
                </div>
            </div>
        `;

        const reportEl = document.getElementById('report-content');
        if (reportEl) reportEl.innerHTML = reportHtml;

        const modal = document.getElementById('report-modal');
        if (modal) modal.style.display = 'block';
    }

    // 根据平均延误确定服务水平（HCM标准）
    getServiceLevel(avgDelay) {
        if (avgDelay <= 10) return { grade: 'A', name: '畅通', desc: '车辆几乎无延误，自由流行驶', cls: 'sl-a' };
        if (avgDelay <= 20) return { grade: 'B', name: '较好', desc: '延误很小，基本无排队', cls: 'sl-b' };
        if (avgDelay <= 35) return { grade: 'C', name: '一般', desc: '延误可接受，有少量排队', cls: 'sl-c' };
        if (avgDelay <= 55) return { grade: 'D', name: '拥挤', desc: '延误较大，排队明显', cls: 'sl-d' };
        if (avgDelay <= 80) return { grade: 'E', name: '拥堵', desc: '延误很大，排队较长', cls: 'sl-e' };
        return { grade: 'F', name: '严重拥堵', desc: '延误超限，排队溢出', cls: 'sl-f' };
    }

    updateStats() {
        const el = (id) => document.getElementById(id);
        if (el('stats-passed')) el('stats-passed').textContent = this.stats.passed;
        if (el('stats-waiting')) el('stats-waiting').textContent = this.stats.waiting;
        if (el('stats-vehicles')) el('stats-vehicles').textContent = this.stats.total;
        if (el('stats-bikes')) el('stats-bikes').textContent = this.bikes.length;
        if (el('stats-pedestrians')) el('stats-pedestrians').textContent = this.pedestrians.length;
        if (el('stats-delay')) el('stats-delay').textContent = this.stats.passed > 0 ? (this.stats.totalDelay / this.stats.passed).toFixed(1) + 's' : '0s';
        if (el('stats-maxqueue')) el('stats-maxqueue').textContent = this.stats.maxQueue;
    }

    updateSpeedUI() {
        const sc = document.getElementById('speed-control');
        if (sc) sc.value = this.speed;
        const sv = document.getElementById('speed-value');
        if (sv) sv.textContent = this.speed.toFixed(1) + 'x';
    }

    rotateCamera(angle) {
        const x = this.camera.position.x;
        const z = this.camera.position.z;
        this.camera.position.x = x * Math.cos(angle) - z * Math.sin(angle);
        this.camera.position.z = x * Math.sin(angle) + z * Math.cos(angle);
        this.camera.lookAt(0, 0, 0);
    }

    showKeyHint(text) {
        let hint = document.getElementById('key-hint');
        if (!hint) {
            hint = document.createElement('div');
            hint.id = 'key-hint';
            hint.style.cssText = 'position:absolute;top:50%;left:50%;transform:translate(-50%,-50%);background:rgba(0,0,0,0.85);color:#00d2ff;padding:15px 30px;border-radius:8px;font-size:18px;font-weight:600;z-index:200;pointer-events:none;transition:opacity 0.5s;';
            document.getElementById('canvas-container')?.appendChild(hint);
        }
        hint.textContent = text;
        hint.style.opacity = '1';
        clearTimeout(this._hintTimer);
        this._hintTimer = setTimeout(() => { hint.style.opacity = '0'; }, 1500);
    }

    animate() {
        requestAnimationFrame(() => this.animate());
        const now = performance.now();
        const dt = (now - this.lastTime) / 1000;
        this.lastTime = now;

        if (this.isRunning) this.updateVehicles(Math.min(dt, 0.1));

        if (this.autoRotate) {
            this.camera.position.x = 70 * Math.cos(Date.now() * 0.0003);
            this.camera.position.z = 70 * Math.sin(Date.now() * 0.0003);
            this.camera.lookAt(0, 0, 0);
        }

        this.renderer.render(this.scene, this.camera);
    }

    setupEventListeners() {
        const $ = (id) => document.getElementById(id);

        $('speed-control')?.addEventListener('input', (e) => {
            this.speed = parseFloat(e.target.value);
            const sv = $('speed-value');
            if (sv) sv.textContent = this.speed.toFixed(1) + 'x';
        });

        $('btn-start')?.addEventListener('click', () => this.isRunning = true);
        $('btn-pause')?.addEventListener('click', () => this.isRunning = false);
        $('btn-reset')?.addEventListener('click', () => {
            this.isRunning = false;
            this.simulationTime = 0;
            this.stats = {
                passed: 0, waiting: 0, total: 0,
                totalDelay: 0, maxQueue: 0, totalWaitTime: 0,
                startTime: 0, history: { delays: [], queues: [], throughputs: [] }
            };
            this.vehicles.forEach(v => this.scene.remove(v.mesh));
            this.vehicles = [];
            this.bikes.forEach(b => this.scene.remove(b.mesh));
            this.bikes = [];
            this.pedestrians.forEach(p => this.scene.remove(p.mesh));
            this.pedestrians = [];
            this.updateStats();
        });

        $('btn-report')?.addEventListener('click', () => this.generateReport());

        // 键盘快捷键控制
        document.addEventListener('keydown', (e) => {
            if (e.target.tagName === 'INPUT' || e.target.tagName === 'TEXTAREA') return;

            switch (e.key.toLowerCase()) {
                case ' ':
                    e.preventDefault();
                    this.isRunning = !this.isRunning;
                    this.showKeyHint(this.isRunning ? '▶ 仿真已开始' : '⏸ 仿真已暂停');
                    break;
                case 'r':
                    this.isRunning = false;
                    this.simulationTime = 0;
                    this.stats = {
                        passed: 0, waiting: 0, total: 0,
                        totalDelay: 0, maxQueue: 0, totalWaitTime: 0,
                        startTime: 0, history: { delays: [], queues: [], throughputs: [] }
                    };
                    this.vehicles.forEach(v => this.scene.remove(v.mesh));
                    this.vehicles = [];
                    this.bikes.forEach(b => this.scene.remove(b.mesh));
                    this.bikes = [];
                    this.pedestrians.forEach(p => this.scene.remove(p.mesh));
                    this.pedestrians = [];
                    this.updateStats();
                    this.showKeyHint('↺ 已重置');
                    break;
                case '+':
                case '=':
                    this.speed = Math.min(3, this.speed + 0.3);
                    this.updateSpeedUI();
                    this.showKeyHint(`⚡ 速度: ${this.speed.toFixed(1)}x`);
                    break;
                case '-':
                    this.speed = Math.max(0.5, this.speed - 0.3);
                    this.updateSpeedUI();
                    this.showKeyHint(`⚡ 速度: ${this.speed.toFixed(1)}x`);
                    break;
                case 'g':
                    this.generateReport();
                    break;
                case 'arrowup':
                    e.preventDefault();
                    this.camera.position.y += 3;
                    this.camera.lookAt(0, 0, 0);
                    break;
                case 'arrowdown':
                    e.preventDefault();
                    this.camera.position.y = Math.max(5, this.camera.position.y - 3);
                    this.camera.lookAt(0, 0, 0);
                    break;
                case 'arrowleft':
                    e.preventDefault();
                    this.rotateCamera(0.1);
                    break;
                case 'arrowright':
                    e.preventDefault();
                    this.rotateCamera(-0.1);
                    break;
                case 'h':
                    const helpEl = document.getElementById('key-help-panel');
                    if (helpEl) {
                        helpEl.style.display = helpEl.style.display === 'none' ? 'block' : 'none';
                    }
                    break;
            }
        });

        // 关闭报告弹窗
        document.querySelector('.report-close')?.addEventListener('click', () => {
            const modal = document.getElementById('report-modal');
            if (modal) modal.style.display = 'none';
        });

        $('auto-rotate')?.addEventListener('change', (e) => this.autoRotate = e.target.checked);

        window.addEventListener('resize', () => {
            const canvas = $('simulation-canvas');
            if (!canvas) return;
            this.camera.aspect = canvas.clientWidth / canvas.clientHeight;
            this.camera.updateProjectionMatrix();
            this.renderer.setSize(canvas.clientWidth, canvas.clientHeight);
        });

        const canvas = $('simulation-canvas');
        if (!canvas) return;
        let isDragging = false, prev = { x: 0, y: 0 };

        canvas.addEventListener('mousedown', (e) => { isDragging = true; prev = { x: e.clientX, y: e.clientY }; });
        canvas.addEventListener('mousemove', (e) => {
            if (!isDragging) return;
            const d = { x: e.clientX - prev.x, y: e.clientY - prev.y };
            const dq = new THREE.Quaternion()
                .setFromAxisAngle(new THREE.Vector3(0, 1, 0), d.x * 0.01)
                .multiply(new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), d.y * 0.01));
            this.camera.quaternion.multiplyQuaternions(dq, this.camera.quaternion);
            prev = { x: e.clientX, y: e.clientY };
        });
        canvas.addEventListener('mouseup', () => isDragging = false);
        canvas.addEventListener('wheel', (e) => {
            this.camera.position.multiplyScalar(1 + e.deltaY * 0.001);
            this.camera.lookAt(0, 0, 0);
        });
    }

    initCharts() {
        const ctx = document.getElementById('stats-chart')?.getContext('2d');
        if (!ctx) return;
        this.chart = new Chart(ctx, {
            type: 'line',
            data: {
                labels: [],
                datasets: [{
                    label: '通过车辆数',
                    data: [],
                    borderColor: '#22c55e',
                    tension: 0.3,
                    fill: false
                }]
            },
            options: {
                responsive: true,
                scales: { x: { display: false }, y: { beginAtZero: true } }
            }
        });

        setInterval(() => {
            if (this.chart) {
                this.chart.data.labels.push('');
                this.chart.data.datasets[0].data.push(this.stats.passed);
                if (this.chart.data.labels.length > 40) {
                    this.chart.data.labels.shift();
                    this.chart.data.datasets[0].data.shift();
                }
                this.chart.update();
            }
        }, 1000);
    }
}

document.addEventListener('DOMContentLoaded', () => new TrafficSimulation());