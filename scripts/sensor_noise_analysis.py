import pandas as pd
import numpy as np
import matplotlib.pyplot as plt
import sys

from scipy import stats
from scipy.signal import welch, find_peaks
from statsmodels.graphics.tsaplots import plot_acf
from statsmodels.stats.diagnostic import acorr_ljungbox
from statsmodels.tsa.stattools import adfuller, kpss

import warnings
from statsmodels.tools.sm_exceptions import InterpolationWarning

warnings.simplefilter("ignore", InterpolationWarning)

# =========================================================
# CONFIGURATION
# =========================================================

# Path to CSV file
CSV_FILE = "logs\\test_04_814_cm_distance_matrices.csv"

# Name of the column containing sensor measurements
MEASUREMENT_COLUMN = "d_2_1_cm"

# Known ground-truth value
TRUE_VALUE = 814.0

# Number of lags for autocorrelation analysis
ACF_LAGS = 50

# Sampling frequency (Hz)
# Set according to your sensor sampling rate
FS = 12.5

# Ignore first N samples
SKIP_FIRST_SAMPLES = 0

OUTPUT_TXT_FILE = "logs\\test_04_814_cm_analysis_output.txt"

class Tee:
    def __init__(self, *files):
        self.files = files

    def write(self, data):
        for f in self.files:
            f.write(data)

    def flush(self):
        for f in self.files:
            f.flush()


# =========================================================
# LOAD DATA
# =========================================================

# Read CSV file
df = pd.read_csv(CSV_FILE)

# Extract measurement vector
raw_measurements = df[MEASUREMENT_COLUMN].values
measurements = raw_measurements[SKIP_FIRST_SAMPLES:]
measurements = measurements[measurements != 0]
measurements = measurements[measurements < (TRUE_VALUE + 130)]
print(f"Length of measurement vector after cleaning: {len(measurements)} out of {len(raw_measurements)} total samples ({len(measurements) / len(raw_measurements) * 100:.1f}%)")

output_file = open(OUTPUT_TXT_FILE, "w", encoding="utf-8")
original_stdout = sys.stdout
sys.stdout = Tee(sys.stdout, output_file)

# =========================================================
# COMPUTE ERROR VECTOR
# =========================================================

# Error = measured value - true value
error = measurements - TRUE_VALUE


# =========================================================
# BASIC STATISTICAL ANALYSIS
# =========================================================

# Mean error (constant bias)
bias = np.mean(error)

# Standard deviation of noise
std = np.std(error)

# Variance of noise
variance = np.var(error)

# Distribution asymmetry
skewness = stats.skew(error)

# Distribution tail heaviness
# Gaussian distribution should be close to 3
kurtosis = stats.kurtosis(error, fisher=False)

print("=================================================")
print("BASIC STATISTICS")
print("=================================================")

print(f"Bias (mean error): {bias:.6f}")
print(f"Standard deviation: {std:.6f}")
print(f"Variance: {variance:.6f}")
print(f"Skewness: {skewness:.6f}")
print(f"Kurtosis: {kurtosis:.6f}")


# =========================================================
# NORMALITY TESTS
# =========================================================

# Shapiro-Wilk normality test
# H0: data is normally distributed
shapiro_stat, shapiro_p = stats.shapiro(error)

print("\n=================================================")
print("SHAPIRO-WILK NORMALITY TEST")
print("=================================================")

print(f"Statistic: {shapiro_stat:.6f}")
print(f"p-value: {shapiro_p:.6f}")

if shapiro_p > 0.05:
    print("Result: Cannot reject Gaussian assumption")
else:
    print("Result: Noise is likely NOT Gaussian")


# Anderson-Darling normality test
ad_result = stats.anderson(error, dist='norm', method='interpolate')

print("\n=================================================")
print("ANDERSON-DARLING TEST")
print("=================================================")

print(f"Statistic: {ad_result.statistic:.6f}")


# =========================================================
# GAUSSIAN FIT
# =========================================================

# Fit Gaussian distribution to the error vector
mu_fit, sigma_fit = stats.norm.fit(error)

print("\n=================================================")
print("GAUSSIAN FIT PARAMETERS")
print("=================================================")

print(f"Estimated mean (mu): {mu_fit:.6f}")
print(f"Estimated std (sigma): {sigma_fit:.6f}")


# =========================================================
# DISTRIBUTION FIT COMPARISON
# =========================================================

print("\n=================================================")
print("DISTRIBUTION FIT COMPARISON")
print("=================================================")

# Candidate distributions.
# Notes:
# - t, laplace, logistic, gennorm are useful for heavy tails.
# - cauchy is very heavy-tailed and can be unstable, but useful as a comparison.
# - chi2 is included only as a diagnostic; it is usually not natural for signed errors.
candidate_distributions = {
    "normal": stats.norm,
    "student_t": stats.t,
    "laplace": stats.laplace,
    "logistic": stats.logistic,
    "cauchy": stats.cauchy,
    "generalized_normal": stats.gennorm,
    "skew_normal": stats.skewnorm,
    "chi_square_shifted": stats.chi2,
}

USE_DISCRETE_LIKELIHOOD = True  # Better for integer-valued centimeter measurements

def safe_log_likelihood(data, dist, params, discrete=True):
    """
    Compute log-likelihood.

    For integer-valued data, use interval probability:
        P(x - 0.5 <= X < x + 0.5)
    This is more appropriate than continuous PDF at x.
    """
    data = np.asarray(data)

    if discrete:
        p = dist.cdf(data + 0.5, *params) - dist.cdf(data - 0.5, *params)
    else:
        p = dist.pdf(data, *params)

    # Avoid log(0)
    p = np.maximum(p, 1e-300)

    return np.sum(np.log(p))


fit_results = []

for name, dist in candidate_distributions.items():
    try:
        params = dist.fit(error)

        loglik = safe_log_likelihood(
            error,
            dist,
            params,
            discrete=USE_DISCRETE_LIKELIHOOD
        )

        k = len(params)          # number of fitted parameters
        n = len(error)

        aic = 2 * k - 2 * loglik
        bic = k * np.log(n) - 2 * loglik

        # KS test is approximate here because parameters were estimated from data.
        # Use it as a rough diagnostic, not as the final decision criterion.
        ks_stat, ks_p = stats.kstest(error, dist.cdf, args=params)

        fit_results.append({
            "name": name,
            "dist": dist,
            "params": params,
            "loglik": loglik,
            "k": k,
            "aic": aic,
            "bic": bic,
            "ks_stat": ks_stat,
            "ks_p": ks_p,
        })

    except Exception as e:
        print(f"{name}: fit failed: {e}")


# Sort by AIC, lower is better
fit_results = sorted(fit_results, key=lambda r: r["aic"])

print("\nDistribution ranking by AIC:")
print("Lower AIC/BIC is better.\n")

for i, r in enumerate(fit_results, start=1):
    print(f"{i}. {r['name']}")
    print(f"   params: {r['params']}")
    print(f"   log-likelihood: {r['loglik']:.3f}")
    print(f"   AIC: {r['aic']:.3f}")
    print(f"   BIC: {r['bic']:.3f}")
    print(f"   KS statistic: {r['ks_stat']:.6f}")
    print(f"   KS p-value, approximate: {r['ks_p']:.6f}")
    print()


best_fit = fit_results[0]

print("Best distribution by AIC:")
print(f"{best_fit['name']}")
print(f"Parameters: {best_fit['params']}")

# Delta AIC interpretation
print("\nDelta AIC relative to best model:")
best_aic = best_fit["aic"]

for r in fit_results:
    delta = r["aic"] - best_aic
    print(f"{r['name']}: ΔAIC = {delta:.3f}")

print("""
Rule of thumb for ΔAIC:
- 0 to 2: similar support
- 4 to 7: weaker support
- >10: much weaker support

Do not choose a distribution only by p-value.
Prefer AIC/BIC + histogram + QQ plot + domain logic.
""")


# =========================================================
# OUTLIER DETECTION
# =========================================================

# Compute z-scores
z_scores = np.abs(stats.zscore(error))

# Detect samples farther than 3 sigma
outliers = np.where(z_scores > 3)[0]

print("\n=================================================")
print("OUTLIER ANALYSIS")
print("=================================================")

print(f"Number of outliers: {len(outliers)}")


# =========================================================
# HISTOGRAM + GAUSSIAN FIT
# =========================================================

plt.figure(figsize=(10, 5))

# Plot normalized histogram
count, bins, _ = plt.hist(
    error,
    bins=50,
    density=True,
    alpha=0.6,
    label="Error Histogram"
)

# Plot fitted Gaussian PDF
pdf = stats.norm.pdf(bins, mu_fit, sigma_fit)

plt.plot(
    bins,
    pdf,
    linewidth=2,
    label="Gaussian Fit"
)

plt.title("Error Distribution")
plt.xlabel("Error")
plt.ylabel("Density")
plt.legend()
plt.grid(True)


# =========================================================
# HISTOGRAM + BEST FITTED DISTRIBUTIONS
# =========================================================

plt.figure(figsize=(10, 5))

count, bins, _ = plt.hist(
    error,
    bins=np.arange(np.min(error) - 0.5, np.max(error) + 1.5, 1),
    density=True,
    alpha=0.6,
    label="Error Histogram"
)

x_plot = np.linspace(np.min(error) - 3, np.max(error) + 3, 1000)

# Plot top 4 fitted distributions by AIC
for r in fit_results[:4]:
    y_plot = r["dist"].pdf(x_plot, *r["params"])
    plt.plot(
        x_plot,
        y_plot,
        linewidth=2,
        label=f"{r['name']} fit"
    )

plt.title("Error Distribution - Best Fitted Models")
plt.xlabel("Error [cm]")
plt.ylabel("Density")
plt.legend()
plt.grid(True)


# =========================================================
# QQ PLOT
# =========================================================

# Visual test for Gaussianity
plt.figure(figsize=(6, 6))

stats.probplot(error, dist="norm", plot=plt)

plt.title("QQ Plot")


# =========================================================
# QQ PLOT AGAINST BEST FITTED DISTRIBUTION
# =========================================================

plt.figure(figsize=(6, 6))

sorted_error = np.sort(error)
n = len(sorted_error)

# Plotting positions
p = (np.arange(1, n + 1) - 0.5) / n

# Theoretical quantiles from best fitted distribution
theoretical_q = best_fit["dist"].ppf(p, *best_fit["params"])

plt.scatter(theoretical_q, sorted_error, s=12)

min_q = min(np.min(theoretical_q), np.min(sorted_error))
max_q = max(np.max(theoretical_q), np.max(sorted_error))

plt.plot([min_q, max_q], [min_q, max_q], linewidth=2)

plt.title(f"QQ Plot - Best Fit: {best_fit['name']}")
plt.xlabel("Theoretical Quantiles")
plt.ylabel("Empirical Quantiles")
plt.grid(True)


# =========================================================
# AUTOCORRELATION ANALYSIS
# =========================================================

# Check whether the noise is white or correlated
fig, ax = plt.subplots(figsize=(10, 5))

plot_acf(error, lags=ACF_LAGS, ax=ax)

ax.set_title("Autocorrelation Function")


# =========================================================
# POWER SPECTRAL DENSITY (PSD)
# =========================================================

# Analyze frequency-domain characteristics of the noise
f, Pxx = welch(
    error,
    fs=FS,
    nperseg=min(256, len(error))
)

plt.figure(figsize=(10, 5))

plt.semilogy(f, Pxx)

plt.title("Power Spectral Density")
plt.xlabel("Frequency [Hz]")
plt.ylabel("PSD")
plt.grid(True)


# =========================================================
# ERROR VS TIME
# =========================================================

# Detect drift, trends, or bursts
plt.figure(figsize=(12, 5))

plt.plot(error)

plt.title("Error vs Time")
plt.xlabel("Sample Index")
plt.ylabel("Error")

plt.grid(True)


print("\n=================================================")
print("ADDITIONAL NOISE STRUCTURE ANALYSIS")
print("=================================================")

# 1. RMS error
rmse = np.sqrt(np.mean(error**2))
print(f"RMSE: {rmse:.6f}")

# 2. Median and MAD - robust spread
median_error = np.median(error)
mad = stats.median_abs_deviation(error, scale='normal')
print(f"Median error: {median_error:.6f}")
print(f"MAD robust std estimate: {mad:.6f}")

# 3. Signal-to-bias ratio
print(f"Abs bias / std ratio: {abs(bias) / std:.6f}")

# 4. Autocorrelation numeric test: Ljung-Box
lb = acorr_ljungbox(error, lags=[10, 20, 50], return_df=True)
print("\nLjung-Box autocorrelation test:")
print(lb)

# 5. Stationarity tests
adf_stat, adf_p, *_ = adfuller(error)
print(f"\nADF test p-value: {adf_p:.6f}")

try:
    kpss_stat, kpss_p, *_ = kpss(error, regression='c', nlags='auto')
    print(f"KPSS test p-value: {kpss_p:.6f}")
except Exception as e:
    print(f"KPSS failed: {e}")

# 6. Linear drift estimate
x = np.arange(len(error))
slope, intercept, r_value, p_value, std_err = stats.linregress(x, error)

print("\nLinear drift estimate:")
print(f"Slope per sample: {slope:.9f}")
print(f"Slope per second: {slope * FS:.9f}")
print(f"Drift p-value: {p_value:.6f}")
print(f"R^2: {r_value**2:.6f}")

# 7. PSD peak detection
peaks, props = find_peaks(Pxx, prominence=np.max(Pxx) * 0.05)

print("\nDominant PSD peaks:")
if len(peaks) == 0:
    print("No strong periodic peaks detected")
else:
    for idx in peaks[:10]:
        print(f"Frequency: {f[idx]:.4f} Hz, PSD: {Pxx[idx]:.6e}")

# 8. Spectral slope: white/pink/brown estimate
valid = (f > 0) & (Pxx > 0)
log_f = np.log10(f[valid])
log_p = np.log10(Pxx[valid])

spectral_slope, _, r, p, _ = stats.linregress(log_f, log_p)

print("\nSpectral slope:")
print(f"Slope: {spectral_slope:.6f}")
print(f"R^2: {r**2:.6f}")

if spectral_slope > -0.5:
    print("Approx noise type: white-ish")
elif spectral_slope > -1.5:
    print("Approx noise type: pink-ish / low-frequency correlated")
else:
    print("Approx noise type: brown-ish / random-walk-like")


sys.stdout = original_stdout
output_file.close()

# =========================================================
# SUMMARY INTERPRETATION
# =========================================================

print("\n=================================================")
print("INTERPRETATION GUIDE")
print("=================================================")

print("""
1. Bias:
   - Non-zero mean indicates constant sensor offset.

2. Gaussian Noise:
   - Histogram should look bell-shaped.
   - QQ plot should approximately follow a straight line.
   - Shapiro p-value > 0.05 supports Gaussianity.

3. White Noise:
   - Autocorrelation should be near zero for non-zero lags.
   - PSD should be relatively flat.

4. Colored Noise:
   - Slow autocorrelation decay indicates temporal correlation.

5. Periodic Noise:
   - Sharp peaks in PSD indicate periodic interference.

6. Drift:
   - Slow trend in error-vs-time plot indicates drift.

7. Outliers:
   - Many >3σ samples may indicate impulsive noise.
""")


# =========================================================
# SHOW ALL FIGURES
# =========================================================

plt.show()
