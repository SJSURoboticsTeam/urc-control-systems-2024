#include <cstring>
#include <libhal-util/i2c.hpp>
#include <resource_list.hpp>
#include <serial_commands.hpp>

namespace sjsu::drivers::serial_commands {

int parse_int(std::span<hal::byte> p_str)
{
  char* end;
  int val =
    std::strtol(reinterpret_cast<char*>(p_str.begin().base()), &end, 10);
  if (end != reinterpret_cast<char*>(p_str.end().base())) {
    throw invalid_argument{ "Failed to parse integer." };
  }
  return val;
}

float parse_float(std::span<hal::byte> p_str)
{
  char* end;
  float val = std::strtod(reinterpret_cast<char*>(p_str.begin().base()), &end);
  if (end != reinterpret_cast<char*>(p_str.end().base())) {
    throw invalid_argument{ "Failed to parse float." };
  }
  return val;
}

handler::read_status handler::read()
{
  while (true) {
    if (m_cursor >= m_line.size()) {
      hal::print(*m_console,
                 "\nError: exceeded max command length 256 characters\n");
      m_cursor = 0;
      return read_status::overflow;
    }

    std::span<hal::byte> view{ m_line.begin() + m_cursor, 1 };
    auto n = m_console->read(view).data.size();
    if (n < 1) {
      return read_status::incomplete;
    }

    // echo received key back to client
    m_console->write(view);

    switch (view[0]) {
      // Ctrl-C (end-of-text)
      case 3:
        view[0] = '\n';
        m_console->write(view);
        m_cursor = 0;
        continue;
      case 127:   // delete
      case '\b':  // backspace
        view[0] = ' ';
        m_console->write(view);
        view[0] = '\b';
        m_console->write(view);
        if (m_cursor > 0) {
          m_cursor--;
        }
        continue;
      case '\r':
        view[0] = '\n';
        m_console->write(view);
        [[fallthrough]];
      case '\n':
        m_cursor = 0;
        return read_status::complete;
    }
    m_cursor++;
  }
}

// split() splits the current line into segments delimited by the separator
void handler::parse(inplace_vector<std::span<hal::byte>, 128>& p_segments,
                    hal::byte p_separator,
                    hal::byte p_end)
{
  if (m_line.size() == 0) {
    return;
  }

  size_t segment_start = 0;

  for (size_t i = 0; i < m_line.size(); i++) {
    char c = m_line[i];
    if (c == p_end) {
      if (i - 1 < 0) {
        // '<END>'
        return;
      } else if (m_line[i - 1] == p_separator) {
        // ' <END>'
        return;
      } else {
        // 'C<END>'
        std::span<hal::byte> view{
          m_line.begin() + segment_start,
          m_line.begin() + i,
        };
        p_segments.push(view);
        return;
      }
    } else if (c == p_separator) {
      if (i - 1 < 0) {
        // ' '
      } else if (m_line[i - 1] == p_separator) {
        // '  '
      } else {
        // 'C '
        // [segment_start, i)
        std::span<hal::byte> view{
          m_line.begin() + segment_start,
          m_line.begin() + i,
        };
        p_segments.push(view);
      }
    } else {
      if (i - 1 < 0) {
        // 'C'
        segment_start = 0;
      } else if (m_line[i - 1] == p_separator) {
        // ' C'
        segment_start = i;
      } else {
        // 'CC'
      }
    }
  }
}

/**
 * @brief does p_str have prefix p_prefix
 */
bool handler::has_prefix(char const* p_prefix, std::span<hal::byte> p_str)
{
  size_t prefix_size = strlen(p_prefix);
  if (prefix_size > p_str.size()) {
    return false;
  }
  // prefix_size <= p_str.size()
  for (size_t i = 0; i < p_str.size(); i++) {
    if (p_prefix[i] != p_str[i]) {
      return false;
    }
  }
  return true;
}

handler::handler(hal::v5::strong_ptr<hal::serial> p_console)
  : m_cursor{ 0 }
  , m_console{ p_console }
{
}

// handle() reads the currently available bytes from the serial console and
// executes a command if it is complete.
void handler::handle(std::span<def> p_commands)
{
  switch (read()) {
    case read_status::complete:
      break;
    case read_status::incomplete:
    case read_status::overflow:
      return;
  }

  // size = maximum # of segments
  //
  // supposing the prefix is 1 char and each param is 1 char -> 1/2 of the
  // line must be spaces.
  //
  // thus, max # of segments = 256/2 = 128
  inplace_vector<std::span<hal::byte>, 128> segments;

  parse(segments, ' ', '\n');
  if (segments.length() == 0) {
    return;
  }

  std::span<hal::byte> prefix = segments.array()[0];
  if (prefix.size() == 0) {
    return;
  }

  std::span<std::span<hal::byte>> params{
    segments.array().begin() + 1, segments.array().begin() + segments.length()
  };
  for (auto const& cmd : p_commands) {
    if (!has_prefix(cmd.m_prefix, prefix)) {
      continue;
    }
    cmd.m_callback(params);
    return;
  }
  hal::print(*m_console, "Unknown command.\n");
}

}  // namespace sjsu::drivers::serial_commands
