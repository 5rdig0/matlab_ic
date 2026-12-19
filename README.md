# Controle Preditivo de Drones sob Interferência Atmosférica

Este repositório reúne a simulação em **MATLAB** de um **controle preditivo não linear (NMPC)** aplicado a um quadrirrotor, com perturbações que representam interferência atmosférica (vento).

O trabalho é resultado do projeto de Iniciação Científica *"Estudo de Controlador Preditivo baseado em Modelos para controle de trajetória de um quadrotor para aplicações de inspeção em plataformas de petróleo na presença de perturbações atmosféricas"*, desenvolvido na **Universidade Federal de São João del-Rei (UFSJ)** de outubro de 2023 a setembro de 2024, com bolsa **PIBIC/FAPEMIG**.

- **Bolsista:** Diego Gomes Machado
- **Orientador:** Prof. Eduardo Bento Pereira

O drone precisa seguir uma trajetória circular de 3 m de raio a 1 m de altura. O desempenho do controlador é medido pela **integral do erro quadrático (ISE)** e por um **envelope de tolerância** de ±0,75 m em torno da referência.

## Arquivos

### Modelo do drone
- `getQuadrotorDynamicsAndJacobian.m`: deduz de forma simbólica a dinâmica não linear do quadrirrotor (12 estados e 4 entradas, que são as velocidades dos rotores ao quadrado) e o seu Jacobiano. Ao ser executado, gera os dois arquivos abaixo.
- `QuadrotorStateFcn.m`: equações de estado do drone, usadas como modelo de predição do MPC e na simulação.
- `QuadrotorStateJacobianFcn.m`: Jacobiano analítico do modelo, que deixa o otimizador mais rápido e preciso.

### Controle e simulação
- `QuadrotorReferenceTrajectory.m`: gera a trajetória de referência (círculo no plano XY a altura constante).
- `simulation.m`: configura o NMPC (amostragem de 0,1 s, horizonte de predição de 18 passos e de controle de 2 passos, entradas limitadas entre 0 e 10) e simula o voo em malha fechada, calculando o ISE.
- `mult_simulation.m`: repete a simulação para cinco intensidades de vento entre 0 e 0,5 m/s, aplicadas como perturbação aleatória na posição X. Ao final, plota o erro quadrático em função da velocidade do vento.

### Visualização
- `plotQuadrotorTrajectory.m`: plota as posições X, Y e Z do drone junto com a referência e o envelope de tolerância.
- `drone_Animation.m`: animação 3D do drone seguindo a trajetória.
- `Drone_model.m`: exemplo isolado da animação com uma trajetória de teste.

## Como executar

Requer o MATLAB com o **Model Predictive Control Toolbox** e o **Symbolic Math Toolbox**.

```matlab
getQuadrotorDynamicsAndJacobian   % só é necessário se o modelo for alterado
simulation                        % uma simulação
mult_simulation                   % análise com diferentes velocidades de vento
```

Para mudar a intensidade do vento em `simulation.m`, altere o fator em `wk(1) = 0.0*randn(1);`.

## Créditos

A base do modelo e do controlador vem do exemplo *Control of Quadrotor Using Nonlinear Model Predictive Control*, da MathWorks. A animação 3D foi adaptada do código de Jitendra Singh. A inclusão da perturbação atmosférica, o envelope de tolerância e a análise do erro foram desenvolvidos neste trabalho.
