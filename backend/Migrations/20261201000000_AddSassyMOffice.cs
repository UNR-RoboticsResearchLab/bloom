using bloom.Data;
using Microsoft.EntityFrameworkCore.Infrastructure;
using Microsoft.EntityFrameworkCore.Migrations;

namespace bloom.Migrations;

[DbContext(typeof(BloomDbContext))]
[Migration("20261201000000_AddSassyMOffice")]
public sealed class AddSassyMOffice : Migration
{
    protected override void Up(MigrationBuilder migration)
    {
        migration.CreateTable(
            name: "SassyMOffices",
            columns: table => new {
                Id = table.Column<Guid>(type: "char(36)", nullable: false),
                OwnerId = table.Column<string>(type: "varchar(255)", maxLength: 255, nullable: false),
                Sass = table.Column<int>(type: "int", nullable: false),
                Hours = table.Column<string>(type: "varchar(500)", maxLength: 500, nullable: false),
                Location = table.Column<string>(type: "varchar(500)", maxLength: 500, nullable: false),
                Contact = table.Column<string>(type: "varchar(500)", maxLength: 500, nullable: false)
            },
            constraints: table => {
                table.PrimaryKey("PK_SassyMOffices", row => row.Id);
                table.ForeignKey("FK_SassyMOffices_Accounts_OwnerId", row => row.OwnerId, "Accounts", "Id",
                    onDelete: ReferentialAction.Cascade);
            }).Annotation("MySql:CharSet", "utf8mb4");

        migration.CreateTable(
            name: "SassyMMessages",
            columns: table => new {
                Id = table.Column<Guid>(type: "char(36)", nullable: false),
                OfficeId = table.Column<Guid>(type: "char(36)", nullable: false),
                Text = table.Column<string>(type: "varchar(1000)", maxLength: 1000, nullable: false),
                ReplyTo = table.Column<string>(type: "varchar(254)", maxLength: 254, nullable: true),
                CreatedAtUtc = table.Column<DateTime>(type: "datetime(6)", nullable: false)
            },
            constraints: table => {
                table.PrimaryKey("PK_SassyMMessages", row => row.Id);
                table.ForeignKey("FK_SassyMMessages_SassyMOffices_OfficeId", row => row.OfficeId, "SassyMOffices", "Id",
                    onDelete: ReferentialAction.Cascade);
            }).Annotation("MySql:CharSet", "utf8mb4");

        migration.CreateIndex("IX_SassyMOffices_OwnerId", "SassyMOffices", "OwnerId", unique: true);
        migration.CreateIndex("IX_SassyMMessages_OfficeId_CreatedAtUtc", "SassyMMessages", ["OfficeId", "CreatedAtUtc"]);
    }

    protected override void Down(MigrationBuilder migration)
    {
        migration.DropTable("SassyMMessages");
        migration.DropTable("SassyMOffices");
    }
}
