package Nivel0_Contexto {
    doc /*
     * PSI3442 - Projeto de Sistemas Embarcados (P2 - Versao 2.5)
     * Modelo SysML 2.0 - Nivel 0: Contexto, Fronteiras, Fluxos e Requisitos.
     * Abrange Projeto 1 (Familiarizacao - Quadrado P01..P06) e
     * Projeto 2 (Identificacao e "Destruicao" Virtual de Baloes R01..R09)
     * com aeronave DJI Mini 4 Pro em ambiente interno (sala de aula, sem GNSS).
     * Ferramenta alvo: SysON (OMG SysML v2 textual import).
     */

    private import ScalarValues::*;

    // =========================================================================
    // 1. Fluxos de Informacao e Energia na Fronteira do Sistema
    // =========================================================================

    item def ComandoOperador {
        attribute tipo : String; // START, ABORT, PAUSE, SELECT_MISSION
        attribute timestamp_s : Real;
    }

    item def ConfiguracaoMissao {
        attribute arquivoOrigem : String;
        attribute projeto : String; // projeto1_familiarizacao | projeto2_baloes
        attribute seedAleatoriedade : Integer;
    }

    item def StatusObservabilidade {
        attribute estadoMissao : String;
        attribute alvoAtual : String;
        attribute distanciaEstimada_m : Real;
        attribute tempoContinuo_s : Real;
        attribute bateria_pct : Real;
        attribute alertaFalha : String;
    }

    item def LogEvidencia {
        attribute ambiente : String; // simulation | real_flight
        attribute escalaTempo : Real;
        attribute caminhoCsvTelemetria : String;
        attribute caminhoJsonlEventos : String;
        attribute caminhoResumoJson : String;
    }

    item def ObservacaoVisualAmbiente {
        attribute luzAmbienteLux : Real;
        attribute cenaBaloesEObstaculos : String;
    }

    item def ReacaoFisicaAmbiente {
        attribute distanciaPiso_m : Real;
        attribute fluxoOpticoPiso : String;
        attribute perturbacaoAr_mps : Real;
    }

    item def EmpuxoAerodinamico {
        attribute forcaVertical_N : Real;
        attribute torqueGuinada_Nm : Real;
    }

    item def EnergiaEletrica {
        attribute tensao_V : Real;
        attribute corrente_A : Real;
        attribute cargaRestante_pct : Real;
    }

    item def MedicaoReferenciaExterna {
        doc /* Medicao independente reservada exclusivamente a avaliacao pos-voo (R05). */
        attribute distanciaRealBalao_m : Real;
        attribute posicaoRealDrone_m : String;
        attribute incertezaMedicao_m : Real;
    }

    // =========================================================================
    // 2. Definicao de Portas de Fronteira
    // =========================================================================

    port def PortaOperador {
        in item comando : ComandoOperador;
        in item configuracao : ConfiguracaoMissao;
        out item status : StatusObservabilidade;
        out item logs : LogEvidencia;
    }

    port def PortaAmbienteFisico {
        in item cenaVisual : ObservacaoVisualAmbiente;
        in item retornoFisico : ReacaoFisicaAmbiente;
        out item empuxo : EmpuxoAerodinamico;
    }

    port def PortaEnergia {
        in item alimentacao : EnergiaEletrica;
    }

    port def PortaSimulacao {
        in item retornoSimulado : ReacaoFisicaAmbiente;
        in item cenaSimulada : ObservacaoVisualAmbiente;
        out item comandoSimulado : EmpuxoAerodinamico;
    }

    port def PortaAuditoriaExterna {
        in item observacaoExterna : EmpuxoAerodinamico;
        out item medicaoAvaliacao : MedicaoReferenciaExterna;
    }

    // =========================================================================
    // 3. Funcao Global (Nivel 0)
    // =========================================================================

    action def ExecutarMissoesAutonomasIndoor {
        doc /*
         * Funcao global do sistema de interesse: executar autonomamente em sala de aula
         * (ambiente interno sem GNSS confiavel) o voo de familiarizacao em quadrado (P1)
         * e a missao de deteccao, aproximacao <= 5 cm e permanencia >= 60 s junto a
         * baloes de cores-alvo (P2), sob supervisao de seguranca e registro auditavel.
         */
        in comando : ComandoOperador;
        in configuracao : ConfiguracaoMissao;
        in cena : ObservacaoVisualAmbiente;
        in retornoFisico : ReacaoFisicaAmbiente;
        out status : StatusObservabilidade;
        out logs : LogEvidencia;
    }

    // =========================================================================
    // 4. Sistema de Interesse (SOI) e Atores Externos (Nivel 0)
    // =========================================================================

    part def SistemaAutonomoRiscoBaloeiro {
        doc /*
         * Sistema de Interesse (SOI): integra aeronave DJI Mini 4 Pro, controle remoto
         * compativel (RC-N2/RC-N3), aplicacao Android (adaptador DJI MSDK v5), aplicacao
         * de missao em Python e estacao de acompanhamento do operador.
         * A aplicacao de missao NAO roda dentro do controlador de voo fechado do drone.
         */
        attribute modeloAeronave : String = "DJI Mini 4 Pro";
        attribute massaMax_kg : Real = 0.249;
        attribute dimensaoComprimento_m : Real = 0.298;
        attribute dimensaoLargura_m : Real = 0.373;
        attribute dimensaoAltura_m : Real = 0.101;
        attribute pontoReferenciaGeometrico : String = "bottom_chassis_sensor_plane_center";
        attribute usaGnssIndoor : Boolean = false;

        port portaOperador : PortaOperador;
        port portaAmbiente : PortaAmbienteFisico;
        port portaEnergia : PortaEnergia;
        port portaSim : PortaSimulacao;

        perform action funcaoGlobal : ExecutarMissoesAutonomasIndoor;
    }

    part def OperadorHumano {
        doc /* Inicia/interrompe a missao e mantem prioridade manual no radio RC-N2. */
        port portaSistema : ~PortaOperador;
    }

    part def AmbienteFisicoSalaDeAula {
        doc /* Sala de aula: piso, paredes, teto, mobiliario, iluminacao, baloes-alvo e nao alvo. */
        attribute alturaTetoNominal_m : Real = 3.0;
        attribute possuiGnssConfiavel : Boolean = false;
        port portaSistema : ~PortaAmbienteFisico;
    }

    part def FonteEnergiaBateria {
        doc /* Bateria inteligente Li-Po do Mini 4 Pro + baterias do RC-N2, Android e notebook. */
        port portaSistema : ~PortaEnergia;
    }

    part def AmbienteSimulacao3D {
        doc /* Ambiente de teste opcional (simulador 3D) para validacao previa sem aeronave. */
        attribute escalaTempoConfiguravel : Real = 50.0;
        port portaSistema : ~PortaSimulacao;
    }

    part def SistemaValidacaoIndependente {
        doc /*
         * Instrumentacao externa (trena, marcacao de piso, camera externa calibrada)
         * usada apenas para avaliar erros reais. PROIBIDA realimentacao ao controle (R05).
         */
        port portaAuditoria : PortaAuditoriaExterna;
    }

    // Contexto Operacional Instanciado (Nivel 0)
    part contextoOperacional {
        part soi : SistemaAutonomoRiscoBaloeiro;
        part operador : OperadorHumano;
        part salaDeAula : AmbienteFisicoSalaDeAula;
        part fonteEnergia : FonteEnergiaBateria;
        part simuladorTeste : AmbienteSimulacao3D;
        part validacaoExterna : SistemaValidacaoIndependente;

        connect operador.portaSistema to soi.portaOperador;
        connect salaDeAula.portaSistema to soi.portaAmbiente;
        connect fonteEnergia.portaSistema to soi.portaEnergia;
        connect simuladorTeste.portaSistema to soi.portaSim;
    }

    // =========================================================================
    // 5. Requisitos do Sistema (Projeto 1: P01..P06 | Projeto 2: R01..R09)
    // =========================================================================

    requirement def <'P01'> ReqP01_DecolagemEAltura {
        doc /* Decolar verticalmente e atingir 1,80 m em relacao ao piso, declarando e mantendo ponto de referencia geometrico unico. */
        attribute alturaAlvo_m : Real = 1.80;
    }

    requirement def <'P02'> ReqP02_QuadradoHorizontal {
        doc /* Executar quadrado horizontal de 1,50 m mantendo 1,80 m nos vertices A(0;0), B(1,5;0), C(1,5;1,5), D(0;1,5) em referencial local. */
        attribute ladoQuadrado_m : Real = 1.50;
        attribute alturaNominal_m : Real = 1.80;
    }

    requirement def <'P03'> ReqP03_Permanencia60sVertices {
        doc /* Pairar por >= 60 s continuos em A, B, C e D; ao retornar a A estabilizar para pouso sem segunda espera de 60 s. */
        attribute tempoMinimoVertice_s : Real = 60.0;
    }

    requirement def <'P04'> ReqP04_RetornoEPousoSuave {
        doc /* Retornar a A e pousar suavemente com reducao controlada da velocidade vertical, confirmando pouso por telemetria e registro. */
    }

    requirement def <'P05'> ReqP05_ToleranciasEReinicio {
        doc /* Definir previamente tolerancias de posicao (0,20 m), altura (0,15 m), velocidade hover (0,15 m/s) e toque (0,20 m/s); reiniciar contagem se excedidas. */
        attribute tolXY_m : Real = 0.20;
        attribute tolZ_m : Real = 0.15;
        attribute limVelHover_mps : Real = 0.15;
        attribute limVelToqueZ_mps : Real = 0.20;
    }

    requirement def <'P06'> ReqP06_ArquiteturaSysMLELogs {
        doc /* Modelo SysML 2.0 (niveis 0, 1, n), codigo executavel, configuracao, logs separados (real vs sim) e estados de decolagem, deslocamento, permanencia, retorno, pouso e falha. */
    }

    requirement def <'R01'> ReqR01_ConfiguracaoBaloes {
        doc /* Carregar cores-alvo, limites de tempo, condicoes iniciais, parametros da missao e cenario de simulacao de arquivo documentado. */
    }

    requirement def <'R02'> ReqR02_PercepcaoCamera {
        doc /* Detectar e classificar baloes (alvo vs nao alvo) a partir da camera do drone em voo real, tratando FOV, resolucao, iluminacao e oclusoes. */
    }

    requirement def <'R03'> ReqR03_AutonomiaMissaoBaloes {
        doc /* Executar busca, selecao de alvo, aproximacao, confirmacao, afastamento e proximo alvo autonomamente; operador apenas inicia/interrompe. */
    }

    requirement def <'R04'> ReqR04_Distancia5cmEPermanencia60s {
        doc /* Manter 0 < d <= 0,05 m entre superficie do balao e envelope externo do drone (incluindo helices) por >= 60 s continuos sem colisao, com reinicio em violacao e metodo de validacao independente. */
        attribute distanciaMaxAlvo_m : Real = 0.05;
        attribute tempoMinimoBalao_s : Real = 60.0;
    }

    requirement def <'R05'> ReqR05_EstimacaoSemVerdadeReferencia {
        doc /* Estimar distancia e estado apenas com observacoes disponiveis e justificar incerteza; medicoes de referencia nao podem alimentar o controle. */
    }

    requirement def <'R06'> ReqR06_RestricoesObstaculos {
        doc /* Evitar paredes, teto, piso, mobiliario e bexigas nao selecionadas com margens de afastamento declaradas e registro de violacoes. */
    }

    requirement def <'R07'> ReqR07_TratamentoFalhasIndoor {
        doc /* Tratar ausencia de alvos, perda de deteccao, distancia invalida, timeout, perda de comunicacao e bateria baixa com recuperacao/pouso seguro indoor (sem RTH por GNSS). */
    }

    requirement def <'R08'> ReqR08_ObservabilidadeELogs {
        doc /* Exibir estado da missao, alvo atual, distancia estimada, tempo, eventos e falhas em interface com logs exportaveis. */
    }

    requirement def <'R09'> ReqR09_Reprodutibilidade {
        doc /* Permitir execucao documentada em outro computador com dependencias, versoes, parametros e sementes de aleatoriedade identificadas. */
    }

    // Instancias dos requisitos no Nivel 0
    requirement p01 : ReqP01_DecolagemEAltura;
    requirement p02 : ReqP02_QuadradoHorizontal;
    requirement p03 : ReqP03_Permanencia60sVertices;
    requirement p04 : ReqP04_RetornoEPousoSuave;
    requirement p05 : ReqP05_ToleranciasEReinicio;
    requirement p06 : ReqP06_ArquiteturaSysMLELogs;
    requirement r01 : ReqR01_ConfiguracaoBaloes;
    requirement r02 : ReqR02_PercepcaoCamera;
    requirement r03 : ReqR03_AutonomiaMissaoBaloes;
    requirement r04 : ReqR04_Distancia5cmEPermanencia60s;
    requirement r05 : ReqR05_EstimacaoSemVerdadeReferencia;
    requirement r06 : ReqR06_RestricoesObstaculos;
    requirement r07 : ReqR07_TratamentoFalhasIndoor;
    requirement r08 : ReqR08_ObservabilidadeELogs;
    requirement r09 : ReqR09_Reprodutibilidade;
}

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
        attribute protocolo : String = "WebSocket_JSON_20Hz";
        attribute statusImplementacao : String = "PLANEJADO_ETAPA_4";
    }

    part def Mod_DjiAndroidAdapterKotlin {
        attribute diretorio : String = "dji_android_adapter/";
        attribute sdkAlvo : String = "DJI Mobile SDK v5 (Android arm64-v8a)";
        attribute apisPrincipais : String = "IVirtualStickManager, KeyManager, ICameraStreamManager";
        attribute statusImplementacao : String = "PLANEJADO_ETAPA_4";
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
        attribute statusImplementacao : String = "PLANEJADO_PROJETO_2";
    }

    part def Mod_BalloonDistanceEstimatorP2 {
        attribute arquivo : String = "src/mission_core/estimation/distance_estimator.py";
        attribute statusImplementacao : String = "PLANEJADO_PROJETO_2";
    }

    part def Mod_BalloonMissionP2 {
        attribute arquivo : String = "src/projects/projeto2_baloes/run_balloon_mission.py";
        attribute statusImplementacao : String = "PLANEJADO_PROJETO_2";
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
