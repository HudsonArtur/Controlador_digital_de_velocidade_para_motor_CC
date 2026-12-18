/* Biblioteca de supervisão do sistema (FSM, seguranca, arbitragem Local/Remoto e interface local)
 *
 * Autores: João Antônio Pedro Dimitri Farias Martins de Lima e Hudson Artur de Lima Andrade
 * Data: 2026-12-08
 * Versão: 1.0

*/

#ifndef SUPERVISOR_H        /* Guarda de cabecalho */
#define SUPERVISOR_H        /* Definição de cabecalho */

/* Tarefa responsavel pela FSM, seguranca, arbitragem Local/Remoto, leitura da interface local e LEDs */
void task_supervisor(void *pvParameters);   /*pvParameters Ponteiro para sys_ipc_t inicializado no app_main */

#endif /* SUPERVISOR_H */