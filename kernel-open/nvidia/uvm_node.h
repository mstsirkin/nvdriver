/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_UVM_NODE_H
#define NV_RS_UVM_NODE_H
struct device;
int nv_rs_uvm_node_init(void);
void nv_rs_uvm_node_exit(void);
void nv_rs_uvm_retire_gpu_dma(struct device *dev, bool dma_quiesced);
void nv_rs_uvm_schedule_deferred_drain(void);
#endif
