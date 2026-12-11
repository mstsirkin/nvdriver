//! GP107 CUDA acquire, clear and Subdevice teardown for PERF_BOOST.
//!
//! NVIDIA 580.178.04 `_nv058095rm` selects one of two CUDA slots. Its
//! `_nv057380rm` tail updates the Subdevice's held references, and the
//! `_nv000124rm` clear and destructor path releases them. The final release
//! of a permanent request leaves one countdown tick (`_nv050336rm`).
//! The timer reports each live slot's target before it decrements its count
//! (`_nv050332rm`).
//!
//! The GP107 RM Subdevice dispatcher forwards PERF_BOOST to the PMU service.
//! With runtime clock control enabled, the service calls `State::control`
//! under the same serialization as the live policy. The default-clock path
//! acknowledges the CUDA requests without changing clock policy.

use nv_rs_abi::NvStatus;

pub const ACQUIRE_CUDA: u32 = 0x12;
pub const CLEAR_CUDA: u32 = 0x10;
pub const PERMANENT: u32 = u32::MAX;
/// NV_ERR_RESET_REQUIRED: the runtime retains an unverified operating point.
pub const RESET_REQUIRED: NvStatus = NvStatus(0x62);

const CUDA_LIMIT: u32 = 0x13;
const MAX_FINITE_SECONDS: u32 = 3600;
const REFERENCE_ERROR: NvStatus = NvStatus(0xffff);

#[derive(Debug)]
pub struct Admission {
    /// Perf+0x8aa28 in NVIDIA's driver. A value other than 0x13 selects CUDA slot 1.
    pub cuda_selector: u32,
    /// Maximum state index in the installed board policy (Perf+0x380/+0x190).
    pub highest_target: u32,
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub struct Demand {
    /// The live CUDA slots' highest requested target at this timer tick.
    /// The real policy also accounts for its other active constraints.
    pub highest_target: Option<u32>,
    pub slot_zero_active: bool,
}

/// The real board policy and its transition or timer integration.
///
/// Provider errors leave this module's references unchanged. Implementations
/// must reject unsupported policy or unavailable admission before partial side
/// effects, or undo such effects before returning an ordinary rejection. If
/// rollback cannot finish, return RESET_REQUIRED and retain the saved point
/// in the runtime until recovery or retirement. No client owns that recovery.
pub trait Policy {
    /// Read the current policy under the owner's serialization. This scope
    /// requires the CUDA limit group selected by reason 0x13 in NVIDIA's driver.
    /// Reject an unavailable, busy or different policy with its own status.
    fn admit_cuda(&mut self) -> Result<Admission, NvStatus>;

    /// Set the board limit reason 0x13 to this target and request the normal
    /// transition pass. Only return success once the update has been accepted.
    fn acquire_cuda(&mut self, target: u32) -> Result<(), NvStatus>;

    /// Accept the demand reported by the countdown tick modeled on NVIDIA's driver.
    fn update_demand(&mut self, demand: Demand) -> Result<(), NvStatus>;
}

#[derive(Debug, Default)]
pub struct Owner {
    slot: Option<usize>,
    references: u32,
}

impl Owner {
    pub fn is_empty(&self) -> bool {
        self.references == 0
    }
}

#[derive(Clone, Copy, Debug, Default, Eq, PartialEq)]
struct Slot {
    references: u32,
    target: u32,
    countdown: u32,
    permanent: bool,
}

#[derive(Debug, Default)]
pub struct State {
    slots: [Slot; 2],
}

impl State {
    /// Support permanent CUDA acquire (0x12, u32::MAX) and CUDA clear (0x10, 0).
    /// The other two operation codes with the same CUDA bits and overlong
    /// finite durations return the same invalid-argument error as NVIDIA's driver. Finite
    /// successes, the forced-slot and asynchronous encodings, high flag bits,
    /// nonzero clear duration, and non-CUDA clients remain outside this API.
    pub fn control<P: Policy>(
        &mut self,
        owner: &mut Owner,
        policy: &mut P,
        flags: u32,
        duration: u32,
    ) -> Result<(), NvStatus> {
        match (flags, duration) {
            (ACQUIRE_CUDA, PERMANENT) => self.acquire(owner, policy),
            (CLEAR_CUDA, 0) => self.release(owner, 1),
            (ACQUIRE_CUDA, value) if value > MAX_FINITE_SECONDS => Err(NvStatus::INVALID_ARGUMENT),
            (0x11, _) | (0x13, _) => Err(NvStatus::INVALID_ARGUMENT),
            _ => Err(NvStatus::NOT_SUPPORTED),
        }
    }

    fn acquire<P: Policy>(&mut self, owner: &mut Owner, policy: &mut P) -> Result<(), NvStatus> {
        let Admission {
            cuda_selector,
            highest_target,
        } = policy.admit_cuda()?;
        let index = usize::from(cuda_selector != CUDA_LIMIT);
        if owner.slot.is_some_and(|slot| slot != index) {
            return Err(REFERENCE_ERROR);
        }
        let owner_count = owner.references.checked_add(1).ok_or(REFERENCE_ERROR)?;
        let slot = &mut self.slots[index];
        let slot_count = slot.references.checked_add(1).ok_or(REFERENCE_ERROR)?;
        policy.acquire_cuda(highest_target)?;
        *slot = Slot {
            references: slot_count,
            target: highest_target,
            countdown: PERMANENT,
            permanent: true,
        };
        owner.slot = Some(index);
        owner.references = owner_count;
        Ok(())
    }

    fn release(&mut self, owner: &mut Owner, count: u32) -> Result<(), NvStatus> {
        let Some(index) = owner.slot else {
            return Ok(());
        };
        let slot = &mut self.slots[index];
        let owner_count = owner.references.checked_sub(count).ok_or(REFERENCE_ERROR)?;
        let slot_count = slot.references.checked_sub(count).ok_or(REFERENCE_ERROR)?;
        owner.references = owner_count;
        slot.references = slot_count;
        if owner_count == 0 {
            owner.slot = None;
        }
        if slot_count == 0 {
            if slot.permanent {
                slot.countdown = 1;
                slot.permanent = false;
            } else {
                *slot = Slot::default();
            }
        }
        Ok(())
    }

    /// Release exactly the references held by the closing Subdevice.
    pub fn destroy(&mut self, owner: &mut Owner) -> Result<(), NvStatus> {
        if owner.references != 0 {
            self.release(owner, owner.references)?;
        }
        owner.slot = None;
        Ok(())
    }

    pub fn tick<P: Policy>(&mut self, policy: &mut P) -> Result<Demand, NvStatus> {
        let highest_target = self
            .slots
            .iter()
            .filter(|slot| slot.countdown != 0)
            .map(|slot| slot.target)
            .max();
        let demand = Demand {
            highest_target,
            slot_zero_active: self.slots[0].countdown != 0,
        };
        policy.update_demand(demand)?;
        for slot in &mut self.slots {
            if !slot.permanent {
                slot.countdown = slot.countdown.saturating_sub(1);
            }
        }
        Ok(demand)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    struct Model {
        admission: u32,
        target: u32,
        admitted: bool,
        block: Option<NvStatus>,
        applied: Option<u32>,
        fail_acquire: bool,
        demand: Option<Demand>,
        fail_update: bool,
    }

    impl Default for Model {
        fn default() -> Self {
            Self {
                admission: CUDA_LIMIT,
                target: 4,
                admitted: false,
                block: None,
                applied: None,
                fail_acquire: false,
                demand: None,
                fail_update: false,
            }
        }
    }

    impl Policy for Model {
        fn admit_cuda(&mut self) -> Result<Admission, NvStatus> {
            if let Some(status) = self.block {
                return Err(status);
            }
            self.admitted = true;
            Ok(Admission {
                cuda_selector: self.admission,
                highest_target: self.target,
            })
        }

        fn acquire_cuda(&mut self, target: u32) -> Result<(), NvStatus> {
            assert!(self.admitted);
            if self.fail_acquire {
                return Err(NvStatus::NOT_SUPPORTED);
            }
            self.applied = Some(target);
            Ok(())
        }

        fn update_demand(&mut self, demand: Demand) -> Result<(), NvStatus> {
            if self.fail_update {
                return Err(NvStatus::NOT_SUPPORTED);
            }
            self.demand = Some(demand);
            Ok(())
        }
    }

    #[test]
    fn stock_acquire_clear_and_final_tick() {
        let mut state = State::default();
        let mut subdevice = Owner::default();
        let mut policy = Model::default();

        state
            .control(&mut subdevice, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        assert_eq!(policy.applied, Some(4));
        assert_eq!(state.slots[0].countdown, PERMANENT);
        assert_eq!(state.tick(&mut policy).unwrap().highest_target, Some(4));
        state
            .control(&mut subdevice, &mut policy, CLEAR_CUDA, 0)
            .unwrap();
        assert!(!state.slots[0].permanent);
        assert_eq!(state.slots[0].countdown, 1);
        assert_eq!(state.tick(&mut policy).unwrap().highest_target, Some(4));
        assert_eq!(state.tick(&mut policy).unwrap().highest_target, None);
        assert_eq!(
            state.control(&mut subdevice, &mut policy, CLEAR_CUDA, 0),
            Ok(())
        );
    }

    #[test]
    fn repeated_acquire_and_two_subdevices_keep_independent_references() {
        let mut state = State::default();
        let mut first = Owner::default();
        let mut second = Owner::default();
        let mut policy = Model::default();
        for owner in [&mut first, &mut second] {
            state
                .control(owner, &mut policy, ACQUIRE_CUDA, PERMANENT)
                .unwrap();
        }
        state
            .control(&mut first, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        assert_eq!(state.slots[0].references, 3);
        state.destroy(&mut first).unwrap();
        assert!(state.slots[0].permanent);
        assert_eq!(state.slots[0].references, 1);
        state.destroy(&mut second).unwrap();
        assert_eq!(state.slots[0].references, 0);
        assert_eq!(state.slots[0].countdown, 1);
    }

    #[test]
    fn cuda_slots_aggregate_and_a_live_subdevice_cannot_switch_slots() {
        let mut state = State::default();
        let mut first = Owner::default();
        let mut second = Owner::default();
        let mut policy = Model::default();
        state
            .control(&mut first, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        policy.admission = 0x0d;
        policy.target = 6;
        assert_eq!(
            state.control(&mut first, &mut policy, ACQUIRE_CUDA, PERMANENT),
            Err(REFERENCE_ERROR)
        );
        state
            .control(&mut second, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        let demand = state.tick(&mut policy).unwrap();
        assert_eq!(demand.highest_target, Some(6));
        assert!(demand.slot_zero_active);
        assert_eq!(state.slots[0].references, 1);
        assert_eq!(state.slots[1].references, 1);
    }

    #[test]
    fn excess_clear_does_not_consume_another_subdevice_reference() {
        let mut state = State::default();
        let mut first = Owner::default();
        let mut second = Owner::default();
        let mut policy = Model::default();
        for owner in [&mut first, &mut second] {
            state
                .control(owner, &mut policy, ACQUIRE_CUDA, PERMANENT)
                .unwrap();
        }
        state
            .control(&mut first, &mut policy, CLEAR_CUDA, 0)
            .unwrap();
        assert_eq!(
            state.control(&mut first, &mut policy, CLEAR_CUDA, 0),
            Ok(())
        );
        assert_eq!(state.slots[0].references, 1);
        assert!(state.slots[0].permanent);
        policy.admission = 0x0d;
        state
            .control(&mut first, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        assert_eq!(first.slot, Some(1));
        assert_eq!(state.slots[0].references, 1);
    }

    #[test]
    fn invalid_and_unadmitted_requests_do_not_establish_a_reference() {
        let mut state = State::default();
        let mut owner = Owner::default();
        let mut policy = Model {
            block: Some(NvStatus::STATE_IN_USE),
            ..Model::default()
        };
        for (flags, duration, expected) in [
            (0x11, 0, NvStatus::INVALID_ARGUMENT),
            (0x13, 0, NvStatus::INVALID_ARGUMENT),
            (ACQUIRE_CUDA, 3601, NvStatus::INVALID_ARGUMENT),
            (ACQUIRE_CUDA, 3600, NvStatus::NOT_SUPPORTED),
            (ACQUIRE_CUDA, PERMANENT, NvStatus::STATE_IN_USE),
        ] {
            assert_eq!(
                state.control(&mut owner, &mut policy, flags, duration),
                Err(expected)
            );
        }
        assert_eq!(state.slots, [Slot::default(); 2]);
        assert!(owner.slot.is_none());
        assert_eq!(policy.applied, None);
        policy.block = None;
        policy.fail_acquire = true;
        assert_eq!(
            state.control(&mut owner, &mut policy, ACQUIRE_CUDA, PERMANENT),
            Err(NvStatus::NOT_SUPPORTED)
        );
        assert_eq!(state.slots, [Slot::default(); 2]);
        assert!(owner.slot.is_none());
    }

    #[test]
    fn failed_timer_publication_retains_the_pending_release_tick() {
        let mut state = State::default();
        let mut owner = Owner::default();
        let mut policy = Model::default();
        state
            .control(&mut owner, &mut policy, ACQUIRE_CUDA, PERMANENT)
            .unwrap();
        state.destroy(&mut owner).unwrap();
        policy.fail_update = true;
        assert_eq!(state.tick(&mut policy), Err(NvStatus::NOT_SUPPORTED));
        assert_eq!(state.slots[0].countdown, 1);
        policy.fail_update = false;
        assert_eq!(state.tick(&mut policy).unwrap().highest_target, Some(4));
        assert_eq!(state.tick(&mut policy).unwrap().highest_target, None);
    }
}
