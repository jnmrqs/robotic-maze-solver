# 🤖 Maze Solver — LEGO SPIKE Prime

Robô autônomo que resolve labirintos usando a **regra da mão direita**, construído com o **LEGO SPIKE Prime** e programado em **MicroPython** (SPIKE App 3).

Ele usa um **sensor ultrassônico montado sobre um motor giratório** para "olhar" à frente, à direita e à esquerda, e o **giroscópio** do hub para manter o rumo, corrigindo a deriva do giroscópio com a própria parede lateral.

---

## ✨ Funcionalidades

- **Regra da mão direita**: a cada decisão, prefere virar à direita; se não puder, segue em frente; depois esquerda; por último, meia-volta.
- **Sensor ultrassônico giratório**: um único sensor lê frente, direita e esquerda.
- **Calibração automática** da largura do corredor, medindo as duas paredes laterais na partida.
- **Seguimento de parede** com controle proporcional (o robô se mantém centralizado no corredor).
- **Correção de deriva do giroscópio** a partir da inclinação aparente da parede direita ao longo de uma janela de ~80 mm.
- **Detecção de aberturas** laterais com confirmação (evita falsos positivos por ruído ou zona morta do sensor).
- **Detecção de saída**: o robô termina quando se vê "fora" do labirinto em duas decisões seguidas.
- **Log da rota** impresso no console ao final (curva, motivo da parada, leituras e deriva do giroscópio).
- **Matriz de LEDs** do hub mostra a curva escolhida: `R`, `F`, `L` ou `U`.

---

## 🧰 Hardware necessário

| Item | Porta | Função |
|------|-------|--------|
| Motor | `B` | Roda esquerda |
| Motor | `A` | Roda direita |
| Motor | `C` | Giro do sensor (olhar para direita / frente / esquerda) |
| Sensor de distância | `D` | Ultrassônico |
| Hub SPIKE Prime | — | Giroscópio interno e matriz de LEDs |

**Medidas do robô e do labirinto** (em `mm`, ajustáveis no início do código):

| Constante | Valor | Descrição |
|-----------|-------|-----------|
| `INNER_WIDTH` | 200 | Espaço livre entre duas paredes |
| `WALL_THICKNESS` | 5 | Espessura da parede |
| `WHEEL_DIAMETER` | 56 | Diâmetro da roda |
| `SENSOR_RADIUS` | 20 | Eixo do motor do sensor até a face do sensor |
| `SENSOR_OFFSET` | 35 | Eixo do sensor à frente do eixo das rodas |

> Se o seu robô ou labirinto tiver medidas diferentes, ajuste essas constantes.

---

## 🚀 Como usar

1. Monte o robô conforme a tabela de portas acima (ou altere `PORT_*` no código).
2. Abra o **SPIKE App** (versão 3) e crie um projeto em **Python**.
3. Cole o conteúdo de [`maze-solver.py`](maze-solver.py) no projeto.
4. Coloque o robô na **entrada do labirinto**, voltado para o corredor, com **paredes dos dois lados** (necessário para a calibração) e **imóvel**.
5. Execute o programa. Nos primeiros ~2,5 s o robô fica parado para zerar o giroscópio; em seguida calibra a largura do corredor e começa a andar.
6. Ao sair do labirinto, o robô para e imprime o log da rota no console.

### Exemplo de saída

```
n, turn, reason, front, right, left, gyro_offset
(1, 'F', 'opening', 'WALL', 95, 98, 0)
(2, 'R', 'wall', 'WALL', 410, 102, -12)
...
```

---

## 🧠 Como funciona

O código é dividido em classes com responsabilidades bem definidas:

| Classe | Responsabilidade |
|--------|------------------|
| `Geometry` | Distâncias derivadas do tamanho da célula, calibradas pelas paredes |
| `Gyro` | Rumo (em décimos de grau) e correção de deriva pela parede |
| `Sensor` | Leitura do ultrassônico com mediana de 5 amostras e giro do motor |
| `DriftWindow` | Estima a deriva do giroscópio comparando a distância à parede em dois pontos |
| `Segment` | Estado de um corredor entre duas decisões (parada, abertura, parede) |
| `Robot` | Movimentos: andar, girar no lugar, aproximar da parede, seguir corredor |
| `Maze` | Decisão de caminho (regra da mão direita) e laço principal |

### Fluxo principal

```
start()  →  calibra giroscópio e largura do corredor
loop:
    follow()      segue o corredor com o sensor olhando à direita
    _observe()    para no ponto de decisão e mede frente / direita / esquerda
    _choose_turn()  direita → frente → esquerda → meia-volta
    turn_to()     gira no lugar até o novo rumo
até detectar a saída
```

### Prioridade de decisão

1. **Direita livre** → vira à direita (`R`)
2. **Frente livre** → segue em frente (`F`)
3. **Esquerda livre** → vira à esquerda (`L`)
4. **Tudo bloqueado** → confirma os dois lados novamente e, se continuar fechado, faz meia-volta (`U`)

---

## ⚙️ Parâmetros de ajuste

| Constante | Padrão | Efeito |
|-----------|--------|--------|
| `CRUISE_SPEED` | 220 | Velocidade nas retas (°/s) |
| `MIN_SPEED` | 120 | Velocidade mínima (início e fim do trecho) |
| `FRONT_STOP` | 90 | Distância (mm) em que para diante de uma parede |
| `WALL_GAIN` | 2 | Ganho da correção lateral (décimos de grau por mm de erro) |
| `MAX_TILT` | 80 | Inclinação máxima ao corrigir a trajetória |
| `TURN_TOLERANCE` | 15 | Tolerância das curvas (décimos de grau) |
| `OPENING_CONFIRM` | 25 | Quanto (mm) uma abertura precisa persistir |
| `OPENING_ADJUST` | -15 | Ajuste fino (mm) após achar uma abertura |
| `MAX_SEGMENT_CELLS` | 2 | Células por trecho quando a frente está livre |
| `DRIFT_WINDOW_MM` | 80 | Janela de correção da deriva do giroscópio |
| `YAW_SIGN` | -1 | Sinal do giroscópio (virar à direita deve aumentar o rumo) |

---

## 🛠️ Solução de problemas

- **O robô gira para o lado errado**: inverta `YAW_SIGN` (`1` ↔ `-1`).
- **O sensor gira para o lado errado**: inverta o sinal de `LOOK_RIGHT`.
- **Ele bate nas paredes frontais**: aumente `FRONT_STOP`.
- **Faz curvas fora do ponto**: ajuste `OPENING_ADJUST` e `OPENING_CONFIRM`.
- **Anda em zigue-zague**: reduza `WALL_GAIN`.
- **Calibração não acontece**: confirme que há paredes dos dois lados na largada; sem isso o robô usa as medidas padrão (`DEFAULT_CELL`).
- **Parou antes da saída (ou não parou)**: a saída é detectada quando frente, direita e esquerda ficam abertas a mais de `geometry.exit` por duas decisões seguidas.

---

## ⚠️ Limitações

- Funciona bem em labirintos **simplesmente conexos** (sem ilhas), onde a regra da mão direita garante chegar à saída.
- Espera paredes retas e células de tamanho regular.
- Superfícies que absorvem ultrassom (tecido, espuma) podem causar leituras `-1` (sem eco).

---

## 📄 Licença

Defina aqui a licença do projeto (por exemplo, [MIT](https://choosealicense.com/licenses/mit/)).
