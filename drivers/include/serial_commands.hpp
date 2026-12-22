#pragma once
#include <cstring>
#include <libhal-util/serial.hpp>
#include <libhal/error.hpp>
#include <libhal/pointers.hpp>
#include <system_error>

namespace sjsu::drivers::serial_commands {

class invalid_argument : hal::exception
{
public:
  invalid_argument(char const* p_what)
    : hal::exception{ std::errc::argument_out_of_domain, nullptr }
    , m_what{ p_what }
  {
  }

  char const* what()
  {
    return m_what;
  }

private:
  char const* m_what;
};

/**
 * @brief def is a command definition
 */
struct def
{
  /**
   * @brief the command identifier
   *
   * It should contain no spaces and uniquely identify the command.
   */
  char const* m_prefix;
  /**
   * @brief the command callback
   *
   * @param params the parameters of the callback, effectively a list of
   * strings
   *
   * @throws hal::argument_out_of_domain - if the number of parameters given to
   * the callback are not the expected number, or if some parameters are
   * invalid
   */
  std::function<void(std::span<std::span<hal::byte>> params)> m_callback;
};

// C++26 comes with this
template<typename T, size_t N>
class inplace_vector
{
public:
  inplace_vector()
  {
  }

  /**
   * @brief push an element onto the vector
   */
  void push(T e)
  {
    if (m_length == N) {
      throw "Exceeded maximum vector size";
    }
    m_data[m_length] = e;
    m_length++;
  }

  /**
   * @brief gets the number of elements pushed
   */
  size_t length()
  {
    return m_length;
  }

  /**
   * @brief set the length to 0
   */
  void clear()
  {
    m_length = 0;
  }

  /**
   * @brief access the underlying array
   */
  std::array<T, N>& array()
  {
    return m_data;
  }

private:
  size_t m_length{};
  std::array<T, N> m_data{};
};

/**
 * @brief handler reads and executes commands from serial
 */
class handler
{
  std::array<hal::byte, 256> m_line;
  size_t m_cursor;
  hal::v5::strong_ptr<hal::serial> m_console;

  enum class read_status : hal::byte
  {
    complete,
    incomplete,
    overflow
  };

  read_status read();
  void parse(inplace_vector<std::span<hal::byte>, 128>& p_segments,
             hal::byte p_separator,
             hal::byte p_end);
  bool has_prefix(char const* p_prefix, std::span<hal::byte> p_str);

public:
  /**
   * @brief non-blocking read from serial which may execute a command in
   * p_commands
   *
   * @param p_commands a list of command definitions available to execute by
   * the handler based on what is read from serial
   */
  void handle(std::span<def> p_commands);

  /**
   * @brief creates a new command handler
   *
   * @param p_console strong ptr to a serial console which will be used to
   * receive serial commands
   */
  handler(hal::v5::strong_ptr<hal::serial> p_console);
};

/**
 * @brief parses a string to an integer
 *
 * @param p_str the string to parse
 *
 * @throws invalid_argument - if p_str cannot be parsed as an
 * integer
 */
int parse_int(std::span<hal::byte> p_str);

/**
 * @brief parses a string to a float
 *
 * @param p_str the string to parse
 *
 * @throws invalid_argument - if p_str cannot be parsed as a float
 */
float parse_float(std::span<hal::byte> p_str);

}  // namespace sjsu::drivers::serial_commands
