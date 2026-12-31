/**
 * @file envelope.hpp
 * @brief The envelope of an EMG signal: how strong the signal is, without its oscillation.
 *
 * A high-pass filter takes the offset away, and the movement of the electrode and of its cable. The mains are
 * taken away when asked. The rest is rectified, and the root mean square of the last window is taken.
 *
 * The high-pass is a Butterworth filter of second order. 20 Hz and this order are what C. J. De Luca et al.
 * recommend for general use: "Filtering the surface EMG signal: Movement artifact and baseline noise
 * contamination", J. Biomech. 43(8), 2010, doi:10.1016/j.jbiomech.2010.01.027.
 */

#ifndef HORUS_HUMAN__ENVELOPE_HPP_
#define HORUS_HUMAN__ENVELOPE_HPP_

#include <cstddef>
#include <deque>
#include <vector>

namespace horus_human
{

/** @brief A filter of second order for one signal. */
class Filter
{
public:
  /**
   * @brief Take away what is slow.
   * @param frequency  At which the signal is weakened to 0.71 [Hz]; below it by 12 dB for each octave.
   * @param rate       Samples per second [Hz].
   * @return A Butterworth filter.
   */
  static Filter highPass(double frequency, double rate);

  /**
   * @brief Take away one frequency.
   * @param frequency  Which one [Hz].
   * @param width      Between the two frequencies beside it that are weakened to 0.71 [Hz].
   * @param rate       Samples per second [Hz].
   * @return The filter.
   */
  static Filter notch(double frequency, double width, double rate);

  /**
   * @brief Begin as if the signal had been at one level for ever, so that nothing jumps.
   * @param level  Of the signal.
   * @return Of what comes out.
   */
  double settle(double level);

  /**
   * @brief Take the next sample.
   * @param sample  Of the signal.
   * @return The filtered sample.
   */
  double update(double sample);

private:
  double b0_{1.0}; /**< weight of this sample */
  double b1_{0.0}; /**< weight of the one before */
  double b2_{0.0}; /**< weight of the one before that */
  double a1_{0.0}; /**< weight of the result before */
  double a2_{0.0}; /**< weight of the result before that */
  double z1_{0.0}; /**< what the next sample takes over */
  double z2_{0.0}; /**< what the one after it takes over */
};

/** @brief Envelope of one channel. It keeps what it needs between two messages. */
class Envelope
{
public:
  /**
   * @brief Choose the window and the filters.
   * @param window     Length of the window of the root mean square [s].
   * @param high_pass  What is slower is taken away [Hz]. 0 takes nothing away, not even the offset.
   * @param mains      Frequency of the mains, which is taken away [Hz]. 0 takes nothing away.
   */
  Envelope(double window, double high_pass, double mains);

  /**
   * @brief Take the next samples of the channel.
   * @param voltage  Consecutive samples [V]. One that is not a number is left out.
   * @param rate     Samples per second [Hz]. When it changes by more than 1 %, the envelope starts again.
   * @return The envelope at each sample [V]. Empty without samples, and when the rate is not more than twice the
   *         frequency of each filter.
   */
  std::vector<double> update(const std::vector<float> & voltage, double rate);

private:
  /**
   * @brief Begin again with an empty window, and with filters that know the offset.
   * @param voltage  The samples.
   * @param first    The offset is the mean from this sample on.
   * @return False when none of them is a number.
   */
  bool start(const std::vector<float> & voltage, std::size_t first);

  /* -- Config --------------------------------- */
  double window_;    /**< of the root mean square [s] */
  double high_pass_; /**< of the high-pass filter [Hz] */
  double mains_;     /**< that are taken away [Hz] */

  /* -- State ---------------------------------- */
  double rate_{0.0};            /**< of the samples so far [Hz] */
  std::size_t length_{1};       /**< of the window [samples] */
  std::vector<Filter> filters_; /**< one after the other */
  bool started_{false};         /**< the filters know the offset */
  std::deque<double> squares_;  /**< of the filtered samples in the window [V^2] */
  double sum_{0.0};             /**< of the squares [V^2] */
  std::size_t missing_{0};      /**< samples in a row that were not a number */
};

}  // namespace horus_human

#endif  // HORUS_HUMAN__ENVELOPE_HPP_
