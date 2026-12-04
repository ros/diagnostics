/*********************************************************************
 * Software License Agreement (BSD License)
 *
 *  Copyright (c) 2025, Daan Wijffels
 *  All rights reserved.
 *
 *  Redistribution and use in source and binary forms, with or without
 *  modification, are permitted provided that the following conditions
 *  are met:
 *
 *   * Redistributions of source code must retain the above copyright
 *     notice, this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above
 *     copyright notice, this list of conditions and the following
 *     disclaimer in the documentation and/or other materials provided
 *     with the distribution.
 *   * Neither the name of the copyright holder nor the names of its
 *     contributors may be used to endorse or promote products derived
 *     from this software without specific prior written permission.
 *
 *  THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 *  "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 *  LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 *  FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 *  COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 *  INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 *  BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
 *  LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 *  CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 *  LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 *  ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 *  POSSIBILITY OF SUCH DAMAGE.
 *********************************************************************/

/**
 * \author Daan Wijffels
 */

#include "diagnostic_remote_logging/influx_line_protocol.hpp"

#include <gtest/gtest.h>

#include <rclcpp/rclcpp.hpp>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "diagnostic_msgs/msg/diagnostic_status.hpp"
#include "diagnostic_msgs/msg/key_value.hpp"

diagnostic_msgs::msg::KeyValue createKeyValue(const std::string & key, const std::string & value)
{
  diagnostic_msgs::msg::KeyValue output;
  output.key = key;
  output.value = value;
  return output;
}

// Test toInfluxTimestamp
TEST(InfluxTimestampTests, CorrectConversion)
{
  rclcpp::Time time(1672531200, 123456789);
  std::string expected = "1672531200123456789";
  EXPECT_EQ(toInfluxTimestamp(time), expected);
}

// Test escapeSpace
TEST(EscapeSpaceTests, HandlesSpaces)
{
  EXPECT_EQ(escapeSpace("test string"), "test\\ string");
  EXPECT_EQ(escapeSpace("no_space"), "no_space");
  EXPECT_EQ(escapeSpace("multiple spaces here"), "multiple\\ spaces\\ here");
}

// Regression: line-protocol special characters in diagnostic text must be
// escaped so that they cannot corrupt the points written to the database.
TEST(EscapeTests, MeasurementEscapesCommasAndSpaces)
{
  EXPECT_EQ(escapeMeasurement("node,x=1 y"), "node\\,x=1\\ y");
  EXPECT_EQ(escapeMeasurement("first\nsecond,x=1"), "firstsecond\\,x=1");
}

TEST(EscapeTests, TagEscapesCommasEqualsAndSpaces)
{
  EXPECT_EQ(escapeTag("a,b=c d"), "a\\,b\\=c\\ d");
  EXPECT_EQ(escapeTag("line1\nline2"), "line1line2");
}

TEST(EscapeTests, StringFieldValueEscapesQuotesAndBackslashes)
{
  EXPECT_EQ(escapeStringFieldValue("say \"hi\", ok\\no"), "say \\\"hi\\\", ok\\\\no");
  EXPECT_EQ(escapeStringFieldValue("line1\nline2"), "line1line2");
}

// Test is_number
TEST(IsNumberTests, ValidatesNumbers)
{
  EXPECT_TRUE(is_number("123"));
  EXPECT_TRUE(is_number("123.456"));
  EXPECT_TRUE(is_number("-123.456"));
  EXPECT_FALSE(is_number("123abc"));
  EXPECT_FALSE(is_number("abc123"));
  EXPECT_FALSE(is_number(""));
}

// Regression: depending on the standard library, "nan" and "inf" either fail
// to parse as doubles or parse as non-finite values; either way they are not
// valid line-protocol float literals and must be written as quoted strings.
TEST(IsNumberTests, RejectsNonFinite)
{
  EXPECT_FALSE(is_number("nan"));
  EXPECT_FALSE(is_number("inf"));
  EXPECT_FALSE(is_number("-inf"));
}

// Test formatValues
TEST(FormatValuesTests, FormatsKeyValuePairs)
{
  std::vector<diagnostic_msgs::msg::KeyValue> values;
  values.push_back(createKeyValue("key1", "value"));
  values.push_back(createKeyValue("key2", "42"));
  values.push_back(createKeyValue("key3", "-3.14"));
  values.push_back(createKeyValue("key with spaces", "value with spaces"));

  std::string expected =
    "key1=\"value\",key2=42,key3=-3.14,key\\ with\\ "
    "spaces=\"value with spaces\"";
  EXPECT_EQ(formatValues(values), expected);
}

// Test splitName
TEST(SplitNameTests, SplitsCorrectly)
{
  EXPECT_EQ(splitName("diagnostic_name"), std::make_tuple("", "diagnostic_name", ""));

  EXPECT_EQ(splitName("/ns/node_name"), std::make_tuple("ns", "node_name", ""));

  EXPECT_EQ(splitName("/ns/prefix/node_name"), std::make_tuple("ns/prefix", "node_name", ""));

  EXPECT_EQ(
    splitName("/ns/ns2/ns3/node_name: diagnostic description"),
    std::make_tuple("ns/ns2/ns3", "node_name", "diagnostic description"));

  EXPECT_EQ(
    splitName("/simple_ns/node: some long diagnostic name here"),
    std::make_tuple("simple_ns", "node", "some long diagnostic name here"));

  EXPECT_EQ(splitName("just_node: diag"), std::make_tuple("", "just_node", "diag"));
}

// Test statusToInfluxLineProtocol
TEST(StatusToInfluxLineProtocolTests, FormatsCorrectly)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "/test/test2/diagnostic_updater_example: topic1 topic status";
  status.hardware_id = "Device-27-46";
  status.level = 2;
  status.message = "Test message";
  status.values.push_back(createKeyValue("key1", "value1"));
  status.values.push_back(createKeyValue("key2", "42"));

  std::string expected =
    "diagnostic_updater_example,ns=test/test2,name=topic1\\ topic\\ "
    "status,hardware_id=Device-27-46 level=2,message=\"Test message\",key1=\"value1\",key2=42"
    " 1672531200123456789\n";
  std::string output;
  statusToInfluxLineProtocol(output, status, "1672531200123456789");

  EXPECT_EQ(output, expected);
}

// Test diagnosticArrayToInfluxLineProtocol
TEST(DiagnosticArrayToInfluxLineProtocolTests, HandlesMultipleStatuses)
{
  auto diag_msg = std::make_shared<diagnostic_msgs::msg::DiagnosticArray>();
  diag_msg->header.stamp = rclcpp::Time(1672531200, 123456789);

  diagnostic_msgs::msg::DiagnosticStatus status1;
  status1.name = "/ns1/node1: diagnostic description";
  status1.hardware_id = "Device-27-46";
  status1.level = 1;
  status1.message = "First status";
  status1.values.push_back(createKeyValue("keyA", "valueA"));

  diagnostic_msgs::msg::DiagnosticStatus status2;
  status2.name = "node2";
  status2.hardware_id = "12345";
  status2.level = 2;
  status2.message = "Second status";
  status2.values.push_back(createKeyValue("keyB", "42"));

  diagnostic_msgs::msg::DiagnosticStatus status3;
  status3.name = "node3: status";
  status3.level = 3;

  diag_msg->status = {status1, status2, status3};

  std::string output;
  diagnosticArrayToInfluxLineProtocol(output, diag_msg);

  std::string expected =
    "node1,ns=ns1,name=diagnostic\\ description,hardware_id=Device-27-46 level=1,message=\"First "
    "status\",keyA=\"valueA\" 1672531200123456789\n"
    "node2,hardware_id=12345 level=2,message=\"Second status\",keyB=42 1672531200123456789\n"
    "node3,name=status level=3 1672531200123456789\n";

  EXPECT_EQ(output, expected);
}

// Test topLevelStatus
TEST(TopLevelStatusTests, HandlesTopLevelStatus)
{
  auto status = std::make_shared<diagnostic_msgs::msg::DiagnosticStatus>();
  status->level = 1;
  status->name = "toplevel_state";
  auto time = rclcpp::Time(1672531200, 123456789);

  std::string output;
  statusToInfluxLineProtocol(output, *status, time);

  std::string expected = "toplevel_state level=1 1672531200123456789\n";
  EXPECT_EQ(output, expected);
}

// Regression: a message containing a quote and a newline must stay inside
// one point instead of splitting the line.
TEST(StatusToInfluxLineProtocolTests, MessageWithQuoteAndNewlineStaysOnOneLine)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "sensor_node: Temperature";
  status.message = "ok\",a=\"b\"\nsecond,t=1 f=1";

  std::string output;
  statusToInfluxLineProtocol(output, status, "1672531200123456789");

  // Exactly one line: the only newline is the trailing one.
  EXPECT_EQ(output.back(), '\n');
  EXPECT_EQ(output.find('\n'), output.size() - 1);
  EXPECT_EQ(
    output,
    "sensor_node,name=Temperature level=0,message=\"ok\\\",a=\\\"b\\\""
    "second,t=1 f=1\" 1672531200123456789\n");
}

// Regression: ordinary punctuation in diagnostic text must
// not make the line invalid — commas/equals in identifying strings are
// escaped, and non-finite numeric-looking values are written as strings.
TEST(StatusToInfluxLineProtocolTests, BenignSpecialCharactersStayValid)
{
  diagnostic_msgs::msg::DiagnosticStatus status;
  status.name = "/ns/node";
  status.hardware_id = "device,rev=2";
  status.message = "Voltage: 11.1V";
  status.values.push_back(createKeyValue("v,key", "NaN"));

  std::string output;
  statusToInfluxLineProtocol(output, status, "1672531200123456789");

  EXPECT_EQ(output.find('\n'), output.size() - 1);
  EXPECT_EQ(
    output,
    "node,ns=ns,hardware_id=device\\,rev\\=2 level=0,message=\"Voltage: 11.1V\","
    "v\\,key=\"NaN\" 1672531200123456789\n");
}
