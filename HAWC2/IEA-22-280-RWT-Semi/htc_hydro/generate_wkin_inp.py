"""Generate the wave kinematics input files."""

WD = 34
CASE_COUNT = 23
SEEDS_PER_CASE = 18
ESS_SEEDS = tuple(range(50101, 50119))
ESS_HS = 11.307
ESS_TP = 18.505
ESS_GAMMA = 1.0
NSS_HS_VALUES = (
    1.103712315, 1.101917033, 1.133135960, 1.179052649, 1.238605595,
    1.315715154, 1.415226852, 1.536867124, 1.677712549, 1.835816514,
    2.004985600, 2.187994638, 2.386179616, 2.598127096, 2.820814419,
    3.061304068, 3.342349504, 3.617035443, 3.825772621, 4.027470219,
    4.262619016, 4.515806710, 4.783822094,
)
NSS_TP_VALUES = (
    8.556049349, 8.515382435, 8.426188270, 8.310063688, 8.168446846,
    8.006300889, 7.822668853, 7.651423100, 7.519828477, 7.440581338,
    7.431807252, 7.460834063, 7.530243678, 7.643300307, 7.822295046,
    8.046899942, 8.280407397, 8.521314105, 8.754756386, 8.987021024,
    9.219466069, 9.451641026, 9.683539067,
)
NSS_GAMMA = 1.0

def format_number(value):
    """Use Python's shortest round-trip representation for a number."""
    return str(value)

def write_input_file(filename, lines):
    with open(filename, "w", encoding="utf-8", newline="\n") as output_file:
        output_file.write("\n".join(lines) + "\n")

def main():
    for seed in ESS_SEEDS:
        seed_text = str(seed)
        jonswap_lines = [
            "begin wkin_input ;",
            "  wavetype 1 ; ",
            "  wdepth  {} ;".format(WD),
            "  begin ireg_airy ;",
            "    stretching 1;     0=none, 1=wheeler",
            "    spectrum 1;       1=jonswap, 2= Pierson Moscowitz",
            "    jonswap {} {} {} ;".format(
                format_number(ESS_HS),
                format_number(ESS_TP),
                format_number(ESS_GAMMA),
            ),
            "    coef 1500 {};".format(seed_text),
            "    pregen 0;",
            "  end;",
            "end;",
        ]
        write_input_file("ireg_airy_jonswap_s{}.inp".format(seed_text), jonswap_lines)

    seeds = (
        1000 * seed_index + 100 + case_index
        for case_index in range(1, CASE_COUNT + 1)
        for seed_index in range(1, SEEDS_PER_CASE + 1)
    )
    seeds = list(seeds)

    for index, seed in enumerate(seeds):
        wave_height = format_number(NSS_HS_VALUES[index // SEEDS_PER_CASE])
        peak_period = format_number(NSS_TP_VALUES[index // SEEDS_PER_CASE])
        seed_text = str(seed)
        jonswap_lines = [
            "begin wkin_input ;",
            "  wavetype 1 ; ",
            "  wdepth  {} ;".format(WD),
            "  begin ireg_airy ;",
            "    stretching 1;     0=none, 1=wheeler",
            "    spectrum 1;       1=jonswap, 2= Pierson Moscowitz",
            "    jonswap {} {} {} ;".format(
                wave_height, peak_period, format_number(NSS_GAMMA)
            ),
            "    coef 1500 {};".format(seed_text),
            "    pregen 0;",
            "  end;",
            "end;",
        ]
        write_input_file("ireg_airy_jonswap_s{}.inp".format(seed_text), jonswap_lines)

    for index, seed in enumerate(seeds):
        wave_height = format_number(NSS_HS_VALUES[index // SEEDS_PER_CASE])
        peak_period = format_number(NSS_TP_VALUES[index // SEEDS_PER_CASE])
        seed_text = str(seed)
        pm_lines = [
            "begin wkin_input ;",
            "  wavetype 1 ; ",
            "  wdepth  {} ;".format(WD),
            "  begin ireg_airy ;",
            "    stretching 1;     0=none, 1=wheeler",
            "    spectrum 2;       1=jonswap, 2= Pierson Moscowitz",
            "    pm {} {} ;      Hs,T".format(wave_height, peak_period),
            "    coef 1500 {};".format(seed_text),
            "    pregen 0;",
            "  end;",
            "end;",
        ]
        write_input_file("ireg_airy_pm_s{}.inp".format(seed_text), pm_lines)

if __name__ == "__main__":
    main()
