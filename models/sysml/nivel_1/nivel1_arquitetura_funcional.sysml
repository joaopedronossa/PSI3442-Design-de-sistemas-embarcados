package Nivel1_ArquiteturaFuncional {
    doc /*
     * PSI3442 - Modelo SysML 2.0 - Nivel 1: Decomposicao Funcional, Interfaces,
     * Estados (Projeto 1 e Projeto 2), Alocacao aos Elementos Fisicos/Software
     * e Identificacao Explicita de Reutilizacao entre Projeto 1 e Projeto 2.
     */

    private import ScalarValues::*;
    public import Nivel0_Contexto::*;

    // =========================================================================
    // 1. Itens de Fluxo Interno (Nivel 1)
    // =========================================================================

    item def QuadroImagemCamera {
        attribute largura_px : Integer;
        attribute altura_px : Integer;
        attribute taxaQuadros_hz : Real;
        attribute timestamp_s : Real;
    }

    item def TelemetriaAeronave {
        attribute alturaUltrassonica_m : Real;
        attribute altitudeBaroRelativa_m : Real;
        attribute vxBody_mps : Real;
        attribute vyBody_mps : Real;
        attribute vzUp_mps : Real;
        attribute yaw_deg : Real;
        attribute bateria_pct : Real;
        attribute linkOk : Boolean;
        attribute emVoo : Boolean;
        attribute motoresLigados : Boolean;
    }

    item def DeteccoesBaloes {
        attribute quantidadeAlvos : Integer;
        attribute corAlvoPrincipal : String;
        attribute bboxNormalizada : String;
        attribute confianca : Real;
        attribute oclusaoDetectada : Boolean;
    }

    item def EstadoEstimadoMissao {
        attribute x_m : Real;
        attribute y_m : Real;
        attribute z_m : Real;
        attribute vx_mps : Real;
        attribute vy_mps : Real;
        attribute vz_mps : Real;
        attribute yaw_deg : Real;
        attribute distanciaSuperficieAlvo_m : Real;
        attribute incertezaDistancia_m : Real;
    }

    item def ReferenciaTrajetoria {
        attribute xRef_m : Real;
        attribute yRef_m : Real;
        attribute zRef_m : Real;
        attribute vxFf_mps : Real;
        attribute vyFf_mps : Real;
        attribute yawRef_deg : Real;
        attribute modoHover : Boolean;
    }

    item def ComandoVelocidadeBody {
        attribute vxBody_mps : Real;
        attribute vyBody_mps : Real;
        attribute vzUp_mps : Real;
        attribute yawRate_degps : Real;
    }

    item def DecisaoSupervisao {
        attribute estadoAtual : String;
        attribute permissaoAtuacao : Boolean;
        attribute tempoContinuoValido_s : Real;
        attribute contagemReiniciada : Boolean;
        attribute motivoFalha : String;
    }

    // =========================================================================
    // 2. Decomposicao Funcional (Nivel 1) - Com Mapa de Reutilizacao P1 -> P2
    // =========================================================================

    action def F1_AdquirirImagensETelemetria {
        doc /* [REUTILIZADA P1 + P2] Adquire telemetria (20 Hz) em P1/P2 e stream de camera (15-30 fps) em P2. */
        attribute reutilizadaP1P2 : Boolean = true;
        in retornoFisico : ReacaoFisicaAmbiente;
        in cena : ObservacaoVisualAmbiente;
        out telemetria : TelemetriaAeronave;
        out quadroImagem : QuadroImagemCamera;
    }

    action def F2_PerceberEClassificarAlvos {
        doc /* [ESPECIFICA P2] Detecta e classifica baloes (cor-alvo vs nao alvo), trata iluminacao e oclusoes. */
        attribute reutilizadaP1P2 : Boolean = false;
        in quadroImagem : QuadroImagemCamera;
        in configuracao : ConfiguracaoMissao;
        out deteccoes : DeteccoesBaloes;
    }

    action def F3_EstimarEstadoEDistancia {
        doc /* [REUTILIZADA + ESTENDIDA P1 -> P2] Estima pose indoor ENU (P1+P2) e distancia 3D ao envelope das helices (P2). */
        attribute reutilizadaP1P2 : Boolean = true;
        in telemetria : TelemetriaAeronave;
        in deteccoes : DeteccoesBaloes;
        in ultimoComando : ComandoVelocidadeBody;
        out estadoEstimado : EstadoEstimadoMissao;
    }

    action def F4_PlanejarMissaoETrajetoria {
        doc /* [ESTENDIDA P1 -> P2] Gera quadrado trapezoidal de 1,50 m (P1) ou busca/aproximacao/afastamento de baloes (P2). */
        attribute reutilizadaP1P2 : Boolean = true;
        in configuracao : ConfiguracaoMissao;
        in estadoEstimado : EstadoEstimadoMissao;
        in decisao : DecisaoSupervisao;
        out referencia : ReferenciaTrajetoria;
    }

    action def F5_ControlarVooEAproximacao {
        doc /* [100% REUTILIZADA P1 + P2] Controlador malha fechada ENU->BODY (Virtual Stick) + hover + pouso suave em 2 etapas. */
        attribute reutilizadaP1P2 : Boolean = true;
        in estadoEstimado : EstadoEstimadoMissao;
        in referencia : ReferenciaTrajetoria;
        in decisao : DecisaoSupervisao;
        out comandoBody : ComandoVelocidadeBody;
    }

    action def F6_SupervisionarRestricoesEFalhas {
        doc /* [REUTILIZADA + ESTENDIDA P1 -> P2] FSM, temporizador continuo de 60 s com reinicio, geofence, obstaculos e failsafe indoor. */
        attribute reutilizadaP1P2 : Boolean = true;
        in comandoOperador : ComandoOperador;
        in telemetria : TelemetriaAeronave;
        in estadoEstimado : EstadoEstimadoMissao;
        in deteccoes : DeteccoesBaloes;
        out decisao : DecisaoSupervisao;
    }

    action def F7_RegistrarResultadosEObservabilidade {
        doc /* [100% REUTILIZADA P1 + P2] Painel de status, logs CSV/JSONL/JSON separados por ambiente e relatorio grafico. */
        attribute reutilizadaP1P2 : Boolean = true;
        in telemetria : TelemetriaAeronave;
        in estadoEstimado : EstadoEstimadoMissao;
        in decisao : DecisaoSupervisao;
        out status : StatusObservabilidade;
        out logs : LogEvidencia;
    }

    // Fluxo em malha fechada de Nivel 1 (Seccao 5: imagem -> percepcao -> decisao -> comando -> movimento)
    action def CicloMalhaFechadaAutonoma {
        action f1 : F1_AdquirirImagensETelemetria;
        action f2 : F2_PerceberEClassificarAlvos;
        action f3 : F3_EstimarEstadoEDistancia;
        action f6 : F6_SupervisionarRestricoesEFalhas;
        action f4 : F4_PlanejarMissaoETrajetoria;
        action f5 : F5_ControlarVooEAproximacao;
        action f7 : F7_RegistrarResultadosEObservabilidade;

        first f1 then f2;
        first f2 then f3;
        first f3 then f6;
        first f6 then f4;
        first f4 then f5;
        first f5 then f7;
    }

    // =========================================================================
    // 3. Maquinas de Estados (Nivel 1 - P06 e R03/R07)
    // =========================================================================

    state def MaquinaEstadosProjeto1 {
        doc /* Estados obrigatorios de P06: decolagem, deslocamento, permanencia, retorno, pouso e falha. */
        entry;
        state init;
        state decolagem;
        state permanencia;
        state deslocamento;
        state retorno;
        state estabilizacaoRetorno;
        state pouso;
        state concluido;
        state falha;

        transition t_iniciar first init then decolagem;
        transition t_atingiu_A first decolagem then permanencia;
        transition t_fim_60s_vertice first permanencia then deslocamento;
        transition t_atingiu_proximo_vertice first deslocamento then permanencia;
        transition t_iniciar_retorno_D_A first permanencia then retorno;
        transition t_chegou_A_retorno first retorno then estabilizacaoRetorno;
        transition t_iniciar_pouso first estabilizacaoRetorno then pouso;
        transition t_pouso_confirmado first pouso then concluido;

        transition t_falha_decolagem first decolagem then falha;
        transition t_falha_permanencia first permanencia then falha;
        transition t_falha_deslocamento first deslocamento then falha;
        transition t_falha_retorno first retorno then falha;
        transition t_falha_pouso first pouso then falha;
    }

    state def MaquinaEstadosProjeto2 {
        doc /* Estados autonomos do Projeto 2 (R03, R04, R07) reutilizando decolagem, pouso e falha do P1. */
        entry;
        state init;
        state decolagem;
        state busca;
        state selecaoAlvo;
        state aproximacao;
        state permanenciaBalao5cm;
        state afastamento;
        state esperaRecuperacao;
        state pousoSeguro;
        state concluido;
        state falha;

        transition t2_decolar first init then decolagem;
        transition t2_buscar first decolagem then busca;
        transition t2_selecionar first busca then selecaoAlvo;
        transition t2_aproximar first selecaoAlvo then aproximacao;
        transition t2_entrar_faixa_5cm first aproximacao then permanenciaBalao5cm;
        transition t2_perdeu_faixa_5cm first permanenciaBalao5cm then aproximacao;
        transition t2_balao_concluido first permanenciaBalao5cm then afastamento;
        transition t2_proximo_alvo first afastamento then busca;
        transition t2_todos_concluidos first afastamento then pousoSeguro;
        transition t2_perda_deteccao first aproximacao then esperaRecuperacao;
        transition t2_recuperado first esperaRecuperacao then busca;
        transition t2_pouso_ok first pousoSeguro then concluido;
        transition t2_falha_critica first esperaRecuperacao then falha;
    }

    // =========================================================================
    // 4. Interfaces e Elementos Fisicos / Software (Caminho DJI da Secao 6)
    // =========================================================================

    port def PortaDroneAdapter {
        in item comandoBody : ComandoVelocidadeBody;
        out item telemetria : TelemetriaAeronave;
        out item imagem : QuadroImagemCamera;
    }

    port def PortaUSBControle {
        in item comandoSdk : ComandoVelocidadeBody;
        out item telemetriaSdk : TelemetriaAeronave;
        out item videoSdk : QuadroImagemCamera;
    }

    port def PortaEnlaceRadioDJI {
        in item pacoteRadioCmd : ComandoVelocidadeBody;
        out item pacoteRadioTelem : TelemetriaAeronave;
        out item pacoteRadioVideo : QuadroImagemCamera;
    }

    interface def InterfacePythonAndroid {
        doc /* Protocolo Wi-Fi local (WebSocket/UDP JSON + heartbeat <= 0,40 s) entre Python e Android. */
        end ladoMissao : ~PortaDroneAdapter;
        end ladoAdaptador : PortaDroneAdapter;
    }

    interface def InterfaceAndroidRCN2 {
        doc /* Enlace fisico USB Accessory entre Android arm64-v8a (MSDK v5) e controle DJI RC-N2/RC-N3. */
        end ladoAndroid : ~PortaUSBControle;
        end ladoControle : PortaUSBControle;
    }

    interface def InterfaceEnlaceDJIMini4Pro {
        doc /* Enlace proprietario de radiofrequencia DJI O4 entre RC-N2 e aeronave Mini 4 Pro. */
        end ladoControle : ~PortaEnlaceRadioDJI;
        end ladoAeronave : PortaEnlaceRadioDJI;
    }

    part def AeronaveDJIMini4Pro {
        doc /* Hardware DJI Mini 4 Pro com controlador de voo fechado, VPS inferior, IR 3D e camera gimbal. */
        port portaRadio : PortaEnlaceRadioDJI;
        port portaAmbiente : PortaAmbienteFisico;
    }

    part def ControleRemotoRCN2 {
        doc /* Controle sem tela compativel com MSDK v5; prioridade fisica de seguranca do piloto humano. */
        port portaUsb : PortaUSBControle;
        port portaRadio : ~PortaEnlaceRadioDJI;
    }

    part def AdaptadorAndroidMSDKv5 {
        doc /* App Android Kotlin (arm64-v8a) com DJI Mobile SDK v5 (VirtualStickManager, KeyManager, watchdog local). */
        port portaRedePython : PortaDroneAdapter;
        port portaUsb : ~PortaUSBControle;
    }

    part def AplicacaoMissaoPython {
        doc /* Nucleo reutilizavel src/mission_core + executaveis P1 e P2, desacoplado via DroneAdapter. */
        port portaAdaptador : ~PortaDroneAdapter;
        port portaOperador : PortaOperador;

        exhibit state fsmP1 : MaquinaEstadosProjeto1;
        exhibit state fsmP2 : MaquinaEstadosProjeto2;
    }

    part def EstacaoOperador {
        doc /* Interface de comando (iniciar/abortar) e painel de observabilidade/logs (R08). */
        port portaAplicacao : ~PortaOperador;
    }

    part def Simulador3DLocal {
        doc /* Simulador 3D plugavel na mesma interface DroneAdapter (substitui Android+RC+Drone em testes). */
        port portaSimAdapter : PortaDroneAdapter;
    }

    // Arquitetura de Nivel 1 Instanciada
    part arquiteturaNivel1 : SistemaAutonomoRiscoBaloeiro {
        part aeronave : AeronaveDJIMini4Pro;
        part controleRemoto : ControleRemotoRCN2;
        part adaptadorAndroid : AdaptadorAndroidMSDKv5;
        part aplicacaoMissao : AplicacaoMissaoPython;
        part estacaoOperador : EstacaoOperador;
        part simulador : Simulador3DLocal;

        perform action cicloAutonomo : CicloMalhaFechadaAutonoma;

        // Caminho de voo real: Aplicacao Python <-> Adaptador Android <-> RC-N2 <-> Aeronave
        interface linkPythonAndroid : InterfacePythonAndroid
            connect aplicacaoMissao.portaAdaptador to adaptadorAndroid.portaRedePython;
        interface linkAndroidRCN2 : InterfaceAndroidRCN2
            connect adaptadorAndroid.portaUsb to controleRemoto.portaUsb;
        interface linkRadioDJI : InterfaceEnlaceDJIMini4Pro
            connect controleRemoto.portaRadio to aeronave.portaRadio;

        connect estacaoOperador.portaAplicacao to aplicacaoMissao.portaOperador;

        // Alocacoes explicitas Funcao (Nivel 1) -> Elemento Fisico/Software
        allocate cicloAutonomo.f1 to adaptadorAndroid;
        allocate cicloAutonomo.f2 to aplicacaoMissao;
        allocate cicloAutonomo.f3 to aplicacaoMissao;
        allocate cicloAutonomo.f4 to aplicacaoMissao;
        allocate cicloAutonomo.f5 to aplicacaoMissao;
        allocate cicloAutonomo.f6 to aplicacaoMissao;
        allocate cicloAutonomo.f7 to estacaoOperador;
    }

    // =========================================================================
    // 5. Satisfacao de Requisitos no Nivel 1
    // =========================================================================

    satisfy p01 by arquiteturaNivel1.aplicacaoMissao;
    satisfy p02 by arquiteturaNivel1.aplicacaoMissao;
    satisfy p03 by arquiteturaNivel1.aplicacaoMissao;
    satisfy p04 by arquiteturaNivel1.aplicacaoMissao;
    satisfy p05 by arquiteturaNivel1.aplicacaoMissao;
    satisfy p06 by arquiteturaNivel1;
    satisfy r01 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r02 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r03 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r04 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r05 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r06 by arquiteturaNivel1.aplicacaoMissao;
    satisfy r07 by arquiteturaNivel1.adaptadorAndroid;
    satisfy r08 by arquiteturaNivel1.estacaoOperador;
    satisfy r09 by arquiteturaNivel1.aplicacaoMissao;
}
