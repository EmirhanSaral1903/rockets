"""Paralel Monte Carlo için ortak süreç havuzu.

Neden gerekli?
    numpy ve scipy (cvxpy üzerinden) OpenBLAS kullanır. OpenBLAS içe aktarıldığı
    anda çekirdek sayısı kadar iş parçacığı için bellek ayırır: 20 çekirdekli
    makinede süreç başına ~3.7 GB. 18 paralel süreçte bu ~67 GB eder. Bizim
    simülasyonlarımızda matrisler küçüktür; çok iş parçacıklı BLAS hız
    kazandırmaz, paralellik zaten süreç düzeyindedir.

    Sınır, numpy içe aktarılmadan ÖNCE ortam değişkeniyle verilmelidir. Alt
    süreçler ebeveynin ortamını devralır; bu yüzden make_pool() değişkenleri
    havuzu oluşturmadan hemen önce ayarlar. Böylece betikte numpy daha önce
    içe aktarılmış olsa bile işçi süreçler korunur.

Kullanım (tüm paralel betikler bunu kullanmalı, ProcessPoolExecutor'ı doğrudan değil):

    from landing.parallel import make_pool
    with make_pool() as ex:
        for out in ex.map(job, jobs):
            ...
"""

import os
from concurrent.futures import ProcessPoolExecutor

THREAD_VARS = ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS",
               "NUMEXPR_NUM_THREADS")


def limit_threads(n: int = 1) -> None:
    """BLAS/OpenMP iş parçacığı sayısını sınırlar (bu süreç ve alt süreçleri).
    Bu sürecin kendisi için yalnızca numpy içe aktarılmadan önce çağrılırsa etkilidir."""
    for v in THREAD_VARS:
        os.environ[v] = str(n)


def default_workers() -> int:
    """Makineyi kilitlememek için iki çekirdek boş bırakılır."""
    return max(1, (os.cpu_count() or 2) - 2)


def make_pool(workers: int = None) -> ProcessPoolExecutor:
    """İşçi süreçleri tek iş parçacıklı BLAS ile çalışan bir süreç havuzu."""
    limit_threads(1)
    return ProcessPoolExecutor(workers or default_workers())
