package NivelN_Implementacao {
    doc /*
     * PSI3442 - Modelo SysML 2.0 - Nivel n de Implementacao (Proposta e Modulos P1 Implementados).
     *
     * Justificativa da profundidade adotada (Secao 4):
     * - Nivel 0: Fronteira do sistema, atores externos, fluxos globais e requisitos P01..P06, R01..R09.
     * - Nivel 1: 7 funcoes principais, maquinas de estados P1/P2 e alocacao aos elementos fisicos/software.
     * - Nivel 2 (este pacote - modulos/classes): decomposicao em modulos de software Python e Kotlin
     *   mapeados 1-para-1 aos arquivos reais do repositorio (src/ e dji_android_adapter/).
     * - Nivel 3 (funcoes folha): algoritmos, estruturas de dados, unidades SI, referenciais,
     *   taxas de atualizacao (20 Hz controle, 10-20 Hz Virtual Stick, 15-30 fps camera),
     *   temporizacoes (60,0 s continuos, timeout 0,40 s) e tratamento de erros.
     * Essa profundidade encerra exatamente onde cada funcao folha e diretamente implementavel e
     * testavel por teste unitario ou de simulacao, evitando decomposicao artificial excessiva.
     */

    private import ScalarValues::*;
    public import Nivel0_Contexto::*;
    public import Nivel1_ArquiteturaFuncional::*;

    // =========================================================================
    // 1. Contratos de Dados de Implementacao (Unidades SI e Referenciais)
    // =========================================================================

    item def TelemetryFrameContract :> TelemetriaAeronave {
        attribute timestamp_s : Real;
        attribute referencialVelocidade : String = "BODY";
        attribute resolucaoUltrassonica_m : Real = 0.10;
        attribute faixaUltrassonicaMin_m : Real = 0.30;
        attribute faixaUltrassonicaMax_m : Real = 12.00;
    }

    item def Pose3DContract :> EstadoEstimadoMissao {
        attribute referencialPose : String = "LOCAL_ENU_TAKEOFF";
        attribute speed3d_mps : Real;
        attribute speedXy_mps : Real;
    }

    item def VelocityCommandContract :> ComandoVelocidadeBody {
        attribute referencialComando : String = "BODY";
        attribute modoRollPitch : String = "VELOCITY_MPS";
        attribute modoThrottle : String = "VELOCITY_MPS";
        attribute modoYaw : String = "ANGULAR_VELOCITY_DEGPS";
        attribute taxaEnvioAlvo_hz : Real = 20.0;
    }

    item def BalloonObservationContract :> DeteccoesBaloes {
        attribute referencialCamera : String = "CAMERA_OPTICAL_FRAME";
        attribute diametroAparente_px : Real;
        attribute distanciaEnvelopeHelices_m : Real;
        attribute idBalaoPersistente : String;
        attribute concluidoVirtualmente : Boolean;
    }

    // =========================================================================
    // 2. Funcoes Folha Implementaveis e Verificaveis (Nivel 3)
    // =========================================================================

    // --- Folhas de F1 (Aquisicao e Adaptacao) ---
    action def Leaf_PollTelemetry20Hz {
        doc /* Arquivo: src/adapters/common/drone_adapter.py | dji_android_adapter (KeyManager MSDK v5). Taxa: 20 Hz. */
        attribute taxa_hz : Real = 20.0;
        attribute timeoutLink_s : Real = 0.40;
        out frame : TelemetryFrameContract;
    }

    action def Leaf_SendVirtualStick20Hz {
        doc /* Arquivo: dji_android_adapter (IVirtualStickManager.sendVirtualStickAdvancedParam). Watchdog local freia se > 0,35 s sem comando. */
        attribute taxa_hz : Real = 20.0;
        attribute watchdogHover_s : Real = 0.35;
        attribute watchdogPousoLocal_s : Real = 2.00;
        in cmd : VelocityCommandContract;
    }

    action def Leaf_AcquireCameraFrameP2 {
        doc /* [P2] Arquivo: dji_android_adapter (ICameraStreamManager) -> ponte Python. Taxa alvo: 15-30 fps. */
        attribute taxa_hz : Real = 15.0;
        out frameImg : QuadroImagemCamera;
    }

    // --- Folhas de F2 (Percepcao - Especifica P2) ---
    action def Leaf_SegmentAndClassifyBalloons {
        doc /* [P2] Arquivo planejado: src/mission_core/perception/balloon_detector.py. Discrimina cores-alvo vs nao alvo e trata iluminacao/oclusao. */
        in frameImg : QuadroImagemCamera;
        in config : ConfiguracaoMissao;
        out obs : BalloonObservationContract;
    }

    // --- Folhas de F3 (Estimacao) ---
    action def Leaf_FuseAltitudeComplementary {
        doc /* [P1+P2] Arquivo: src/mission_core/estimation/state_estimator.py (IndoorStateEstimator.update). EMA sem runaway entre barometro, vz e KeyUltrasonicHeight (1 dm). */
        attribute taxa_hz : Real = 20.0;
        attribute alphaBiasBaro : Real = 0.02;
        in frame : TelemetryFrameContract;
        out pose : Pose3DContract;
    }

    action def Leaf_IntegrateVpsOdometryWithZupt {
        doc /* [P1+P2] Arquivo: src/mission_core/estimation/state_estimator.py. Rotaciona (vx,vy) BODY->LOCAL_ENU por (yaw-yaw0) com ZUPT abaixo de 0,025 m/s em hover. */
        attribute limiarZupt_mps : Real = 0.025;
        in frame : TelemetryFrameContract;
        in ultimoCmd : VelocityCommandContract;
        out pose : Pose3DContract;
    }

    action def Leaf_EstimateBalloonSurfaceDistance {
        doc /* [P2] Arquivo planejado: src/mission_core/estimation/distance_estimator.py. Estima distancia minima superficie do balao -> envelope das helices + incerteza. */
        in obs : BalloonObservationContract;
        in pose : Pose3DContract;
        out distanciaMin_m : Real;
        out incerteza_m : Real;
    }

    // --- Folhas de F4 (Planejamento) ---
    action def Leaf_SampleTrapezoidalLeg {
        doc /* [P1] Arquivo: src/mission_core/planning/square_planner.py (TrapezoidalLegPlanner.sample). Perfil suave v_cruzeiro=0,35 m/s, a_max=0,25 m/s^2. */
        attribute velCruzeiro_mps : Real = 0.35;
        attribute acelMax_mps2 : Real = 0.25;
        in tempoAresta_s : Real;
        out ref : ReferenciaTrajetoria;
    }

    action def Leaf_PlanBalloonSearchAndApproach {
        doc /* [P2] Arquivo planejado: src/mission_core/planning/balloon_planner.py. Busca em sala, aproximacao 0 < d <= 0,05 m, rastreio relativo e afastamento seguro. */
        attribute margemObstaculo_m : Real = 0.40;
        attribute faixaAlvoMax_m : Real = 0.05;
        in pose : Pose3DContract;
        in obs : BalloonObservationContract;
        out ref : ReferenciaTrajetoria;
    }

    // --- Folhas de F5 (Controle) ---
    action def Leaf_ComputeClosedLoopVelocityBody {
        doc /* [P1+P2] Arquivo: src/mission_core/control/flight_controller.py (PositionVelocityController.compute_position_command). PD XY + PID Z anti-windup + P Yaw + rotacao ENU->BODY. */
        attribute velMaxXy_mps : Real = 0.45;
        attribute velMaxZ_mps : Real = 0.35;
        attribute deadbandHoverXy_m : Real = 0.03;
        in pose : Pose3DContract;
        in ref : ReferenciaTrajetoria;
        out cmd : VelocityCommandContract;
    }

    action def Leaf_ComputeTwoStageSoftLanding {
        doc /* [P1+P2] Arquivo: src/mission_core/control/flight_controller.py (compute_soft_landing_command). Etapa 1: -0,28 m/s ate 0,45 m; Etapa 2: -0,12 m/s ate toque (<= 0,20 m/s). */
        attribute vzEtapa1_mps : Real = -0.28;
        attribute alturaTransicao_m : Real = 0.45;
        attribute vzEtapa2_mps : Real = -0.12;
        attribute alturaAutoLand_m : Real = 0.18;
        in pose : Pose3DContract;
        out cmd : VelocityCommandContract;
    }

    // --- Folhas de F6 (Supervisao e Seguranca) ---
    action def Leaf_EvaluateContinuousHover60s {
        doc /* [P1+P2] Arquivo: src/mission_core/supervision/mission_supervisor.py (_check_hover_tolerances). Reinicia t_hover=0 e emite HOVER_TIMER_RESET se qualquer limite de P05/R04 falhar. */
        attribute duracaoContinuaAlvo_s : Real = 60.0;
        attribute tolPosXY_m : Real = 0.20;
        attribute tolAltZ_m : Real = 0.15;
        attribute limVelHover_mps : Real = 0.15;
        in pose : Pose3DContract;
        out decisao : DecisaoSupervisao;
    }

    action def Leaf_CheckGeofenceBatteryAndLinkFailsafe {
        doc /* [P1+P2] Arquivo: src/mission_core/supervision/mission_supervisor.py. Dispara FAILSAFE indoor (hover + pouso local, use_gnss_rth=false) em bateria <= 20%, link > 0,40 s, geofence ou timeout. */
        attribute batMinDecolagem_pct : Real = 35.0;
        attribute batFailsafe_pct : Real = 20.0;
        attribute timeoutLink_s : Real = 0.40;
        attribute usaGnssRth : Boolean = false;
        in frame : TelemetryFrameContract;
        in pose : Pose3DContract;
        out decisao : DecisaoSupervisao;
    }

    // --- Folhas de F7 (Registro e Auditoria) ---
    action def Leaf_RecordTelemetryEventsAndSummary {
        doc /* [P1+P2] Arquivo: src/mission_core/telemetry_ui/mission_logger.py (MissionLogger). Exporta telemetry.csv (20 Hz), events.jsonl, summary.json, trajectory_report.svg e ground_truth_eval.csv (separado). */
        attribute taxaLog_hz : Real = 20.0;
        in frame : TelemetryFrameContract;
        in pose : Pose3DContract;
        in decisao : DecisaoSupervisao;
        out evidencia : LogEvidencia;
    }

    // =========================================================================
    // 3. Modulos de Software de Implementacao (Nivel 2 -> Arquivos Reais)
    // =========================================================================

    part def Mod_ConfigLoader {
        attribute arquivo : String = "src/adapters/common/config_loader.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_DroneAdapterContract {
        attribute arquivo : String = "src/adapters/common/drone_adapter.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_SimAdapterAndPhysics {
        attribute arquivo : String = "src/simulator/mini4pro_physics.py";
        attribute bridgeArquivo : String = "src/adapters/sim_bridge/sim_adapter.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_DjiBridgePython {
        attribute arquivo : String = "src/adapters/dji_bridge/dji_adapter.py";
        attribute protocolo : String = "WebSocket_RFC6455_JSON_20Hz";
        attribute statusImplementacao : String = "IMPLEMENTADO_TESTADO_MOCK_WS";
    }

    part def Mod_DjiAndroidAdapterKotlin {
        attribute diretorio : String = "dji_android_adapter/";
        attribute sdkAlvo : String = "DJI Mobile SDK v5.20.1 (Android arm64-v8a + RC-N2/RC-N3)";
        attribute apisPrincipais : String = "SDKManager, IVirtualStickManager, KeyManager, ICameraStreamManager";
        attribute statusImplementacao : String = "IMPLEMENTADO_AGUARDANDO_COMPILACAO_E_BANCADA";
    }

    part def Mod_IndoorStateEstimator {
        attribute arquivo : String = "src/mission_core/estimation/state_estimator.py";
        attribute reutilizadoP2 : Boolean = true;
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_TrapezoidalSquarePlanner {
        attribute arquivo : String = "src/mission_core/planning/square_planner.py";
        attribute reutilizadoP2 : Boolean = true;
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_PositionVelocityController {
        attribute arquivo : String = "src/mission_core/control/flight_controller.py";
        attribute reutilizadoP2 : Boolean = true;
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_SquareMissionSupervisor {
        attribute arquivo : String = "src/mission_core/supervision/mission_supervisor.py";
        attribute reutilizadoP2 : Boolean = true;
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_MissionLogger {
        attribute arquivo : String = "src/mission_core/telemetry_ui/mission_logger.py";
        attribute reutilizadoP2 : Boolean = true;
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_Projeto1Runner {
        attribute arquivo : String = "src/projects/projeto1_familiarizacao/run_square_mission.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_BalloonPerceptionP2 {
        attribute arquivo : String = "src/mission_core/perception/balloon_detector.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_BalloonDistanceEstimatorP2 {
        attribute arquivo : String = "src/mission_core/estimation/distance_estimator.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO";
    }

    part def Mod_BalloonMissionP2 {
        attribute arquivo : String = "src/projects/projeto2_baloes/run_balloon_mission.py";
        attribute planejadorArquivo : String = "src/mission_core/planning/balloon_planner.py";
        attribute supervisorArquivo : String = "src/mission_core/supervision/balloon_supervisor.py";
        attribute dashboardArquivo : String = "src/mission_core/telemetry_ui/live_dashboard.py";
        attribute simuladorArquivo : String = "src/simulator/balloon_world.py";
        attribute statusImplementacao : String = "IMPLEMENTADO_E_TESTADO_7_CENARIOS";
    }

    // =========================================================================
    // 4. Instanciacao da Implementacao e Alocacoes Folha -> Modulo de Codigo
    // =========================================================================

    part implementacaoNivelN {
        part cfgLoader : Mod_ConfigLoader;
        part adapterContract : Mod_DroneAdapterContract;
        part simBackend : Mod_SimAdapterAndPhysics;
        part djiBridge : Mod_DjiBridgePython;
        part djiAndroid : Mod_DjiAndroidAdapterKotlin;
        part estimator : Mod_IndoorStateEstimator;
        part plannerP1 : Mod_TrapezoidalSquarePlanner;
        part controller : Mod_PositionVelocityController;
        part supervisorP1 : Mod_SquareMissionSupervisor;
        part logger : Mod_MissionLogger;
        part runnerP1 : Mod_Projeto1Runner;
        part perceptionP2 : Mod_BalloonPerceptionP2;
        part distEstimatorP2 : Mod_BalloonDistanceEstimatorP2;
        part runnerP2 : Mod_BalloonMissionP2;

        // Instancias das acoes folha
        action leafPollTelem : Leaf_PollTelemetry20Hz;
        action leafSendVs : Leaf_SendVirtualStick20Hz;
        action leafCamP2 : Leaf_AcquireCameraFrameP2;
        action leafDetectP2 : Leaf_SegmentAndClassifyBalloons;
        action leafAltFuse : Leaf_FuseAltitudeComplementary;
        action leafVpsOdom : Leaf_IntegrateVpsOdometryWithZupt;
        action leafDistP2 : Leaf_EstimateBalloonSurfaceDistance;
        action leafTrapLeg : Leaf_SampleTrapezoidalLeg;
        action leafPlanP2 : Leaf_PlanBalloonSearchAndApproach;
        action leafCtrlVel : Leaf_ComputeClosedLoopVelocityBody;
        action leafSoftLand : Leaf_ComputeTwoStageSoftLanding;
        action leafHover60 : Leaf_EvaluateContinuousHover60s;
        action leafFailsafe : Leaf_CheckGeofenceBatteryAndLinkFailsafe;
        action leafLog : Leaf_RecordTelemetryEventsAndSummary;

        // Alocacoes explicitas Funcao Folha (Nivel 3) -> Modulo/Arquivo (Nivel 2)
        allocate leafPollTelem to adapterContract;
        allocate leafSendVs to djiAndroid;
        allocate leafCamP2 to djiAndroid;
        allocate leafDetectP2 to perceptionP2;
        allocate leafAltFuse to estimator;
        allocate leafVpsOdom to estimator;
        allocate leafDistP2 to distEstimatorP2;
        allocate leafTrapLeg to plannerP1;
        allocate leafPlanP2 to runnerP2;
        allocate leafCtrlVel to controller;
        allocate leafSoftLand to controller;
        allocate leafHover60 to supervisorP1;
        allocate leafFailsafe to supervisorP1;
        allocate leafLog to logger;
    }

    // Rastreabilidade Requisito -> Modulo de Implementacao
    satisfy p01 by implementacaoNivelN.estimator;
    satisfy p02 by implementacaoNivelN.plannerP1;
    satisfy p03 by implementacaoNivelN.supervisorP1;
    satisfy p04 by implementacaoNivelN.controller;
    satisfy p05 by implementacaoNivelN.supervisorP1;
    satisfy p06 by implementacaoNivelN.logger;
    satisfy r01 by implementacaoNivelN.cfgLoader;
    satisfy r02 by implementacaoNivelN.perceptionP2;
    satisfy r03 by implementacaoNivelN.runnerP2;
    satisfy r04 by implementacaoNivelN.distEstimatorP2;
    satisfy r05 by implementacaoNivelN.estimator;
    satisfy r06 by implementacaoNivelN.supervisorP1;
    satisfy r07 by implementacaoNivelN.djiAndroid;
    satisfy r08 by implementacaoNivelN.logger;
    satisfy r09 by implementacaoNivelN.runnerP1;
}
