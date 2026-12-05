# Segunda Prova — PSI3442 — Projeto de Sistemas Embarcados

**Projeto:** modelagem e demonstração em voo real do risco baloeiro com DJI Mini 4 Pro  
**Versão:** 2.5 — 15/11/2026  
**Docente:** Marcelo Knörich Zuffo (`mkzuffo@usp.br`)

---

## 1. Organização e prazos

A avaliação será realizada em equipes de até três alunos, conforme organização acordada em aula. Todos os entregáveis deverão identificar nome e número USP de cada integrante. A interpretação do problema, a justificativa das decisões e a reprodutibilidade integram a avaliação.

A entrega intermediária da arquitetura será em **27/11/2026**; a entrega final e a apresentação serão em **04/12/2026**, no horário da aula.

Utilizem os materiais do Moodle, o livro-texto e o repositório da disciplina. A solução deve aplicar o método sistêmico de desenvolvimento de engenharia e o modelo espiral, explicitando requisitos, alternativas, riscos, implementação, verificação e revisão dos resultados.

---

## 2. Contexto e objetivo

O risco baloeiro motiva um exercício didático de percepção, planejamento e controle autônomo. Cada equipe deverá modelar e implementar uma missão na qual o DJI Mini 4 Pro identifique balões de cores determinadas em uma sala de aula. A "destruição" será simbólica: aproximar-se do balão identificado a uma distância de até 5 cm e permanecer pairando por pelo menos 60 segundos contínuos. Depois, o drone deverá procurar o próximo balão, até concluir todos os alvos ou atingir uma condição de término ou interrupção. O trabalho compreende dois projetos sequenciais: exercício preliminar de familiarização e missão dos balões.

O ambiente de execução é a sala de aula, com paredes, piso, teto e mobiliário. Será disponibilizado pelo menos um balão, podendo haver vários. As cores-alvo, dimensões, quantidade e distribuição dos balões, posição inicial e limites da missão deverão ser documentados. Declarar as hipóteses de fixação ou movimento dos balões. Caso seja desenvolvido um simulador, esses parâmetros deverão ser configuráveis e as simplificações físicas deverão ser explicitadas. Incluir cores não alvo nos testes de discriminação.

O produto obrigatório é a demonstração em voo real com o DJI Mini 4 Pro dos dois projetos descritos nesta prova. Não se exige rompimento físico dos balões. A simulação é altamente recomendável como etapa de preparação, desenvolvimento e teste antes do contato com o drone real. As equipes poderão propor um ambiente de simulação compatível com as características e interfaces do Mini 4 Pro, antecipando a integração e a identificação de falhas. A simulação é opcional e não substitui a demonstração em voo real.

### 2.1. Questão 1 — Projeto experimental de familiarização

Antes de iniciar o Projeto 2, cada equipe deverá desenvolver e demonstrar em voo real um projeto preliminar de voo autônomo do DJI Mini 4 Pro. É altamente recomendável testar previamente esse exercício em simulação. O exercício deverá utilizar a mesma arquitetura de comando, supervisão e registro que será empregada no desafio dos balões.

- **P01** — Decolar verticalmente a partir do ponto inicial e atingir 1,80 m de altura em relação ao piso. Declarar o ponto de referência geométrico da aeronave utilizado para medir essa altura e mantê-lo em todas as medições.
- **P02** — Executar um quadrado horizontal com quatro arestas de 1,50 m, mantendo a altura de 1,80 m durante os deslocamentos e as permanências. Adotar um referencial local e apresentar os vértices `A=(0; 0; 1,80)`, `B=(1,50; 0; 1,80)`, `C=(1,50; 1,50; 1,80)` e `D=(0; 1,50; 1,80)`, em metros, com `A` acima do ponto inicial de decolagem. O sentido de percurso poderá ser escolhido pela equipe.
- **P03** — Permanecer pairando por pelo menos 60 segundos contínuos em cada um dos quatro vértices. Para evitar contagem ambígua, seguir a sequência: decolar até `A`, pairar 60 s em `A`, percorrer `A → B`, pairar 60 s em `B`, percorrer `B → C`, pairar 60 s em `C`, percorrer `C → D`, pairar 60 s em `D` e percorrer `D → A`. No retorno a `A`, estabilizar para iniciar o pouso; não é exigida uma segunda espera de 60 s nesse vértice. Admite-se o percurso inverso `A → D → C → B → A`, com as mesmas quatro permanências e sem segunda espera no retorno a `A`.
- **P04** — Retornar ao ponto inicial e pousar suavemente, com redução controlada da velocidade vertical na aproximação ao piso. Encerrar a missão após confirmar o pouso. Comprovar o pouso por telemetria e registro da demonstração.
- **P05** — Definir e justificar, antes dos testes, tolerâncias de posição e altura, limite de velocidade para caracterizar voo pairado e limite de velocidade vertical no toque para caracterizar pouso suave. Registrar essas grandezas ao longo do tempo. A contagem de permanência em cada vértice deverá reiniciar se as tolerâncias declaradas forem excedidas. As tolerâncias e os limites propostos deverão ser submetidos aos docentes na entrega intermediária e aprovados antes da demonstração; não poderão ser ampliados retrospectivamente para adequar os resultados.
- **P06** — Entregar o modelo SysML 2.0 com decomposição nos níveis 0, 1 e n, implementação executável, configuração da trajetória, logs e evidências de aceitação em voo real. Modelar estados de decolagem, deslocamento, permanência, retorno, pouso e falha. Os intervalos de 60 segundos deverão ser medidos em tempo real durante a demonstração física. Caso sejam feitos testes em simulação, identificar separadamente seus resultados e a escala de tempo utilizada.

**Critério de progressão** — A equipe deverá comprovar o atendimento de P01 a P06 antes de iniciar a execução em voo real do Projeto 2. Reutilizar e adaptar os módulos de decolagem, controle de trajetória, voo pairado, supervisão e pouso no desafio seguinte. A conclusão deste exercício deverá ser demonstrada em voo real antes da execução do desafio dos balões. O desenvolvimento e os testes sem voo do Projeto 2 poderão ocorrer em paralelo.

---

## 3. Questão 2 — Projeto de identificação e "destruição" virtual de balões

- **R01 — Configuração:** carregar cores-alvo, limites de tempo, condições iniciais e parâmetros da missão de arquivo documentado. Caso haja simulação, incluir também a configuração do cenário.
- **R02 — Percepção:** detectar e classificar balões a partir das imagens da câmera do drone durante o voo real. Justificar campo de visão, resolução, iluminação e tratamento de oclusões. Caso seja utilizada câmera simulada na preparação, documentar sua correspondência com a câmera real e as diferenças observadas.
- **R03 — Autonomia:** executar busca, seleção de alvo, aproximação, confirmação do evento, afastamento e seleção do próximo alvo, até concluir ou abortar a missão. O operador poderá iniciar e interromper a missão, mas não pilotar continuamente para cumprir a tarefa autônoma.
- **R04 — Distância e permanência:** medir ou estimar durante a missão a menor distância entre a superfície da bexiga e o envelope externo do drone, incluindo o volume ocupado pelas hélices. Uma bexiga de cor-alvo será considerada "destruída" virtualmente somente após o drone permanecer pairando, sem colisão, durante pelo menos 60 segundos contínuos no intervalo `0 < d <= 0,05 m`. Na simulação, usar o relógio do simulador; na demonstração física, usar o tempo real. Apresentar o método de medição e a incerteza da distância, distinguindo estimativa e evidência de validação. A contagem começa ao entrar na faixa válida e reinicia se o drone sair dela, perder a confirmação do alvo ou colidir. Registrar início, interrupções, duração contínua, identificação, cor e distância ao longo da permanência; impedir contagem duplicada. No voo real, indicar a conclusão do balão na interface e nos logs, mantendo sua identificação para evitar nova contagem; não é necessário alterar fisicamente a bexiga. Caso haja simulação, sua representação visual poderá mudar após completar o requisito. O controle deverá manter a posição relativa à bexiga caso ela se movimente. A estimativa isolada não comprova o atendimento ao limite: apresentar um método de validação da distância, com incerteza e taxa de amostragem justificadas, para sustentar a permanência contínua na faixa especificada.
- **R05 — Estimação:** o algoritmo de missão deverá estimar a distância usando as observações disponíveis e justificar sua incerteza. Medições independentes de referência poderão ser usadas para avaliar o desempenho, mas não poderão ser fornecidas diretamente ao detector ou planejador. Caso haja simulação, distinguir a verdade de referência do simulador das observações disponibilizadas ao algoritmo e discutir a viabilidade dos sensores representados no equipamento real.
- **R06 — Restrições:** evitar paredes, teto, piso, mobiliário e bexigas não selecionadas. Uma colisão não equivale a uma neutralização. Definir previamente as margens de afastamento dos obstáculos e dos balões não selecionados, distinguindo-as da faixa de aproximação do alvo. Registrar aproximações indevidas a cores não alvo e saídas do volume permitido.
- **R07 — Falhas:** tratar ausência de alvos, perda de detecção, estimativa de distância inválida, tempo excedido, perda de comunicação e recurso energético insuficiente. Definir estados de espera, recuperação, interrupção ou término seguro adequados a uma sala. Não presumir que retorno automático por GNSS seja solução válida em ambiente interno.
- **R08 — Observabilidade:** apresentar estado da missão, alvo atual, distância estimada, tempo, eventos e falhas em interface ou painel de acompanhamento, com logs exportáveis.
- **R09 — Reprodutibilidade:** permitir execução documentada em outro computador, com dependências, versões, parâmetros e sementes de aleatoriedade identificadas, quando aplicáveis.

---

## 4. Decomposição funcional e modelagem em SysML 2.0

A modelagem deverá abranger os dois projetos e identificar as funções e interfaces reutilizadas entre eles. Toda a arquitetura deverá ser modelada em SysML 2.0 no SysON ou em ambiente compatível, identificado pela equipe. Entregar os arquivos editáveis do modelo e vistas legíveis. Imagens ou diagramas em outras ferramentas poderão complementar a apresentação, mas não substituem o modelo SysML 2.0.

- **Nível 0** — Delimitar o sistema de interesse, sua função global, atores externos, cenário de operação, entradas, saídas, fluxos de informação e energia, fronteiras e requisitos. Distinguir drone, aplicação de missão, estação do operador e ambiente físico; incluir o simulador como ambiente de teste, caso utilizado.
- **Nível 1** — Decompor a função global em funções como adquirir imagens, perceber e classificar alvos, estimar estado e distância, planejar a missão, controlar a aproximação, supervisionar restrições e registrar resultados. Definir interfaces, fluxos, estados e alocação dessas funções aos elementos físicos e de software.
- **Nível n de implementação** — Prosseguir a decomposição pelos níveis intermediários necessários até que cada função folha seja implementável e verificável. Não há profundidade única obrigatória: a equipe deverá justificar o nível de detalhe adotado. Identificar módulos, classes ou serviços, algoritmos, estruturas de dados, unidades, referenciais, taxas de atualização, temporizações, contratos de interface e tratamento de erros.

Modelar requisitos, estrutura, ações e estados relevantes, incluindo o fluxo de missão e as transições de falha. Apresentar relações explícitas entre os níveis e uma matriz `requisito → função → elemento de arquitetura → arquivo/função de código → teste e evidência`. A decomposição funcional não deverá ser reduzida a uma lista de componentes.

Os modelos da primeira prova poderão ser reutilizados como referência, mediante análise de adequação ao Mini 4 Pro e ao novo cenário. Justificar diferenças em relação a arquiteturas anteriormente produzidas para outros drones.

---

## 5. Desenvolvimento com inteligência artificial e simulação altamente recomendável

Desenvolver a solução com apoio de ferramentas de IA, em Python ou outra linguagem tecnicamente conveniente e compatível com a arquitetura de integração escolhida. A simulação é altamente recomendável para antecipar testes de percepção, planejamento, controle e tratamento de falhas antes do contato com o DJI Mini 4 Pro real. Cada equipe poderá propor um ambiente de simulação compatível com o drone, justificando simulador, bibliotecas e mecanismo de renderização. A solução final deverá executar a missão em malha fechada no equipamento real: `imagem → percepção → decisão → comando → movimento → nova imagem`.

Caso a equipe desenvolva um ambiente de simulação, recomenda-se uma representação 3D da aproximação espacial, câmera e obstáculos. Uma abordagem simplificada deverá representar as distâncias tridimensionais, colisões e limitações relevantes, com justificativa explícita.

Caso haja simulação, representar dimensões e dinâmica do Mini 4 Pro com parâmetros fundamentados em documentação. Documentar limitações do modelo, atrasos, ruído e hipóteses de localização interna. Não atribuir ao equipamento precisão centimétrica ou sensores sem evidência técnica.

É obrigatório informar as ferramentas de IA utilizadas, suas versões quando disponíveis, os prompts relevantes, os artefatos produzidos e as correções realizadas pela equipe. A responsabilidade pela consistência do modelo, pelo código, pelas referências e pela validação permanece com os alunos.

A geração de código a partir da modelagem poderá ser assistida por IA, mas deverá ser explicada e verificada. Não se presume a existência de um tradutor automático universal de SysML 2.0 para Python ou para SDK DJI. Demonstrar como alterações no modelo repercutem na implementação e como a consistência foi conferida.

---

## 6. Integração com a plataforma DJI

Para o DJI Mini 4 Pro, adotar como referência de integração o DJI Mobile SDK para Android. Verificar na documentação oficial a versão do SDK, o controle remoto e o dispositivo móvel compatíveis com o equipamento disponível, identificando as APIs efetivamente utilizadas.

Organizar a solução com interfaces que separem a lógica de missão do adaptador DJI e, caso utilizado, do simulador. Descrever o caminho `aplicação Android ↔ controle remoto compatível ↔ enlace DJI ↔ aeronave`. A aplicação de missão não será tratada como código instalado no controlador de voo do drone.

Entregar o código-fonte de um adaptador funcional, utilizado na demonstração em voo real, para o Mobile SDK, em Kotlin/Java ou linguagem suportada pelo ambiente escolhido, acompanhado de instruções de compilação e da correspondência entre as interfaces da aplicação e as APIs oficiais; incluir as interfaces simuladas, caso existam. Se a missão estiver em Python, explicitar a interface com a aplicação Android, o protocolo e os efeitos da latência e da perda de comunicação.

Documentar as versões utilizadas, as chamadas compiladas e as APIs efetivamente exercitadas com o drone nos dois projetos. Identificar separadamente testes sem aeronave, mocks e funcionalidades ainda não validadas. Mocks e adaptadores apenas conceituais não substituem a integração funcional exigida para o voo real. Registrar lacunas e seus impactos sobre os requisitos.

O requisito de aproximação a até 5 cm e permanência de pelo menos 60 segundos contínuos será avaliado em voo real. A equipe deverá demonstrar o método de medição e sua incerteza, a integração com o equipamento e o funcionamento do controle e da supervisão. É altamente recomendável verificar previamente esse comportamento em simulação. A simulação não substitui o cumprimento do requisito com o drone real, e a existência de uma API de comando não comprova, por si só, a precisão obtida.

---

## 7. Verificação e demonstração

Definir um plano de testes antes da demonstração final. Para o Projeto 1, verificar decolagem, altura de 1,80 m, quatro arestas de 1,50 m, permanência de 60 segundos em cada vértice, retorno e pouso suave, conforme os critérios declarados. Para o Projeto 2, executar pelo menos: cenário com um único balão-alvo; cenário com múltiplos alvos e cores não alvo; ausência de alvos; iluminação ou oclusão desfavorável; alvo próximo de obstáculo; perda de detecção durante a aproximação ou permanência; e perda de comunicação ou tempo de missão excedido. Os cenários de um e de múltiplos balões integram o plano de verificação; a demonstração presencial utilizará a quantidade disponibilizada pelos docentes, com pelo menos um balão. Evidências complementares dos demais cenários poderão ser apresentadas por registros de ensaios anteriores, simulação ou testes controlados, com o ambiente explicitamente identificado. Os dois projetos deverão, obrigatoriamente, ser demonstrados em voo real.

Apresentar resultados por cenário e, quando houver aleatoriedade, repetições com sementes registradas. Quantificar acertos e erros de classificação, alvos concluídos, eventos indevidos, colisões, tempo de missão, distância mínima de referência medida, com sua incerteza e erro de estimação na aproximação. Declarar critérios de aprovação e comparar resultados com os requisitos. No Projeto 1, registrar erros de altura, trajetória, fechamento do quadrado, tempos de permanência e velocidade vertical no toque. No Projeto 2, registrar o tempo contínuo válido por balão e demonstrar o reinício da contagem após interrupção da condição dos 5 cm.

Demonstrar que o evento de 5 cm usa a geometria definida em R04 e que as decisões do algoritmo não acessam medições independentes reservadas à avaliação. Registrar ao menos um caso de sucesso e evidências da resposta da supervisão a falhas. Ensaios de falhas que possam comprometer o equipamento deverão ser realizados em simulação ou por testes controlados sem voo, claramente identificados.

---

## 8. Entregáveis

- **Entrega intermediária — 27/11/2026:** modelo SysML 2.0 dos níveis 0 e 1; proposta da decomposição até o nível n; requisitos, interfaces, hipóteses e plano de implementação e testes. Incluir a arquitetura dos dois projetos e os critérios quantitativos de aceitação do exercício preliminar.
- **Entrega final — 04/12/2026:** apresentação oral com demonstração dos dois projetos em voo real com o DJI Mini 4 Pro; pacote ZIP no Moodle com código-fonte da aplicação e do adaptador DJI, modelos SysML 2.0 editáveis, configurações, testes e logs; README com instalação e execução; relatório sucinto que permita reprodução; e matriz de rastreabilidade. Incluir evidências da conclusão do exercício preliminar antes do desafio dos balões. Caso a equipe utilize simulação, entregar também seu código, configurações e resultados, identificados separadamente dos resultados de voo real.

O relatório deverá incluir uma seção de até duas páginas com a justificativa técnico-econômica da solução e referências acadêmicas, técnicas e oficiais, além da descrição dos resultados, limitações e uso de IA.

Entregar vídeo narrado de até 2min30s, com trechos identificados dos dois projetos em voo real, critério dos 5 cm e resposta da supervisão a uma falha. O vídeo poderá ser editado ou acelerado, desde que isso seja indicado; os logs completos deverão comprovar os períodos contínuos de 60 segundos em tempo real. A apresentação ao vivo deverá demonstrar os tempos exigidos em voo real e será gravada conforme orientação dos docentes.

---

## 9. Critérios de avaliação — proposta de distribuição

- Modelagem SysML 2.0 e coerência da decomposição nos níveis 0, 1 e n: **30 pontos**
- Execução autônoma dos dois projetos em voo real: **25 pontos** (10 pontos para o exercício preliminar e 15 pontos para identificação, aproximação e permanência junto aos balões)
- Arquitetura do adaptador DJI e evidências de integração: **15 pontos**
- Verificação quantitativa, tratamento de falhas e rastreabilidade: **20 pontos**
- Documentação, reprodutibilidade, apresentação e transparência no uso de IA: **10 pontos**
- **Total:** 100 pontos (sujeito a revisão docente).

---

## 10. Referências técnicas iniciais

- **DJI — Compatibilidade de produtos e SDKs:** https://support.dji.com/help/content?customId=01700000763&documentType=&lang=en&paperDocType=ARTICLE&re=US&spaceId=17
- **DJI — Documentação do Mobile SDK:** https://developer.dji.com/doc/mobile-sdk-tutorial/en/index.html
- **SysON — Ambiente de modelagem:** https://mbse-syson.org/

As referências DJI foram consultadas em 15/11/2026. Cada equipe deverá registrar a documentação e as versões efetivamente usadas.
