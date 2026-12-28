# SADIE II head-related impulse responses

The virtual surround for multi-channel files uses responses measured on
subject D1 of the [SADIE II database](https://www.york.ac.uk/sadie-project/database.html),
by Cal Armstrong, Lewis Thresh and Gavin Kearney at The Audio Lab, Department
of Electronic Engineering, University of York, UK.

- Source: `hrtf/Default HRTF.mhr` from
  [kcat/openal-soft](https://github.com/kcat/openal-soft), commit `cb3c3f34`,
  which converted them to its own format.
- License: Apache License 2.0. The full text is in `LICENSE`.

**Modified:** `tools/gen_hrir.py` takes the responses of the 8 speaker
positions used, applies their delays, cuts them to 80 samples, scales them and
writes them as `src/hrir_data.h`. The original file is not included.
