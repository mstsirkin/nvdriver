/* SPDX-License-Identifier: MIT */
#ifndef NV_RS_UVM_NODE_H
#define NV_RS_UVM_NODE_H
#include <linux/list.h>
#include <linux/types.h>

struct device;
struct nv_rs_uvm_dma_retirement {
    struct list_head pending;
    struct device *dev;
    u32 detached;
};
int nv_rs_uvm_node_init(void);
void nv_rs_uvm_node_exit(void);
void nv_rs_uvm_unmap_gpu_dev(struct device *dev);
void nv_rs_uvm_retire_pci_dma(struct device *dev);
void nv_rs_uvm_begin_dma_retirement(struct nv_rs_uvm_dma_retirement *retirement,
                                    struct device *dev);
void nv_rs_uvm_finish_dma_retirement(struct nv_rs_uvm_dma_retirement *retirement,
                                     bool dma_quiesced);
void nv_rs_uvm_schedule_deferred_drain(void);
#endif
