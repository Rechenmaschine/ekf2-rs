use ekf2::{types::ImuSample, types::SystemFlagUpdate, Ekf, EkfError};
use std::alloc::{alloc, dealloc, AllocError, Allocator, Layout};
use std::cell::Cell;
use std::ptr::NonNull;
use std::sync::atomic::{AtomicUsize, Ordering};

struct CountingAllocator {
    allocations: AtomicUsize,
    deallocations: AtomicUsize,
}

unsafe impl Allocator for CountingAllocator {
    fn allocate(&self, layout: Layout) -> Result<NonNull<[u8]>, AllocError> {
        if layout.size() == 0 {
            return Ok(NonNull::slice_from_raw_parts(NonNull::dangling(), 0));
        }

        let ptr = NonNull::new(unsafe { alloc(layout) }).ok_or(AllocError)?;
        self.allocations.fetch_add(1, Ordering::Relaxed);
        Ok(NonNull::slice_from_raw_parts(ptr, layout.size()))
    }

    unsafe fn deallocate(&self, ptr: NonNull<u8>, layout: Layout) {
        self.deallocations.fetch_add(1, Ordering::Relaxed);
        unsafe { dealloc(ptr.as_ptr(), layout) };
    }
}

#[test]
fn cpp_storage_uses_the_allocator_bound_to_each_instance() {
    let allocator_a = CountingAllocator {
        allocations: AtomicUsize::new(0),
        deallocations: AtomicUsize::new(0),
    };
    let allocator_b = CountingAllocator {
        allocations: AtomicUsize::new(0),
        deallocations: AtomicUsize::new(0),
    };

    let mut ekf_a = Ekf::new_in(&allocator_a).expect("custom allocator A should initialize");
    let mut ekf_b = Ekf::new_in(&allocator_b).expect("custom allocator B should initialize");
    let a_allocations_after_init = allocator_a.allocations.load(Ordering::Relaxed);
    let b_allocations_after_init = allocator_b.allocations.load(Ordering::Relaxed);

    // System flags use a ring buffer created lazily on first use.
    let imu = ImuSample::new(10_000, [0.0; 3], [0.0, 0.0, -0.0981], 0.01, 0.01);
    let flags = SystemFlagUpdate {
        time_us: 10_000,
        ..SystemFlagUpdate::default()
    };
    ekf_a.set_imu_data(&imu);
    ekf_a.set_system_flag_data(&flags);
    ekf_b.set_imu_data(&imu);
    ekf_b.set_system_flag_data(&flags);

    assert!(allocator_a.allocations.load(Ordering::Relaxed) > a_allocations_after_init);
    assert!(allocator_b.allocations.load(Ordering::Relaxed) > b_allocations_after_init);

    let b_deallocations_before_a_drop = allocator_b.deallocations.load(Ordering::Relaxed);

    drop(ekf_a);
    assert_eq!(
        allocator_a.allocations.load(Ordering::Relaxed),
        allocator_a.deallocations.load(Ordering::Relaxed),
        "instance A must return every C++ allocation to allocator A"
    );
    assert_eq!(
        allocator_b.deallocations.load(Ordering::Relaxed),
        b_deallocations_before_a_drop,
        "dropping instance A must not deallocate through allocator B"
    );

    drop(ekf_b);
    assert_eq!(
        allocator_b.allocations.load(Ordering::Relaxed),
        allocator_b.deallocations.load(Ordering::Relaxed),
        "instance B must return every C++ allocation to allocator B"
    );
}

/// Allocator that fails once `budget` allocations have been made.
struct BudgetAllocator {
    budget: Cell<usize>,
    live: Cell<usize>,
}

impl BudgetAllocator {
    fn new(budget: usize) -> Self {
        Self {
            budget: Cell::new(budget),
            live: Cell::new(0),
        }
    }
}

unsafe impl Allocator for BudgetAllocator {
    fn allocate(&self, layout: Layout) -> Result<NonNull<[u8]>, AllocError> {
        if self.budget.get() == 0 {
            return Err(AllocError);
        }
        let ptr = NonNull::new(unsafe { alloc(layout) }).ok_or(AllocError)?;
        self.budget.set(self.budget.get() - 1);
        self.live.set(self.live.get() + 1);
        Ok(NonNull::slice_from_raw_parts(ptr, layout.size()))
    }

    unsafe fn deallocate(&self, ptr: NonNull<u8>, layout: Layout) {
        self.live.set(self.live.get() - 1);
        unsafe { dealloc(ptr.as_ptr(), layout) };
    }
}

#[test]
fn construction_reports_every_allocation_failure() {
    let unlimited = BudgetAllocator::new(usize::MAX);
    drop(Ekf::new_in(&unlimited).expect("construction should succeed"));
    let needed = usize::MAX - unlimited.budget.get();
    assert!(
        needed > 1,
        "construction should allocate the filter buffers"
    );

    for budget in 0..needed {
        let allocator = BudgetAllocator::new(budget);
        let result = Ekf::new_in(&allocator);
        assert!(
            matches!(result, Err(EkfError::AllocFailed)),
            "budget {budget} of {needed} must fail construction"
        );
        assert_eq!(allocator.live.get(), 0, "budget {budget} leaked memory");
    }

    let allocator = BudgetAllocator::new(needed);
    let mut ekf = Ekf::new_in(&allocator).expect("exact budget should succeed");
    let imu = ImuSample::new(10_000, [0.0; 3], [0.0, 0.0, -0.0981], 0.01, 0.01);
    ekf.set_imu_data(&imu);
    let _ = ekf.update();
}
